//! The on-the-fly decryption engines of the STM32U5: RM0456 rev 7 chapter 52.
//!
//! OTFDEC1 is between the bus and OCTOSPI1's window, and OTFDEC2 before that of
//! OCTOSPI2. Each decrypts what is read from its four regions there, with
//! AES-128 in counter mode. [`Regions`] does that
//! for the OCTOSPI's model. With ENC set it encrypts instead: a word written to
//! an address in a region reads back encrypted, and never reaches the OCTOSPI.
//!
//! A region whose key has no valid CRC, for which the four key registers must
//! be written once each in their order, reads as zeros and sets KEIF. An access
//! to the keys or a locked region that the manual rules out sets SEIF.
//!
//! No time is modelled for the keystream, which takes "up to 11 cycles"
//! (section 52.3.3).
// TODO: measure on hardware what the keystream adds to a read from the OCTOSPI,
// and whether a key of zeros with a valid CRC counts as "null".
//!
//! With TrustZone on, only Secure code writes the registers, and with PRIV in
//! OTFDEC_PRIVCFGR only privileged code reaches them: `crate::trustzone` has
//! both.
//!
//! The model does not hear whether an access of the window is a fetch, and
//! refuses what depends on that.
//!
//! Not modelled, and a fault:
//!
//! - the enhanced encryption (MODE at 11), which is proprietary, and reading a
//!   region with a reserved MODE
//! - an access to a region with the OTFDEC's clock disabled in RCC
//! - regions that overlap, and those that end before they start
//! - another MODE with KEYLOCK set, for which sections 52.6.3 and 52.6.8 give
//!   no answer
//! - with ENC set: an access outside the regions, one that is not of a word, as
//!   the core's fetches are not, a read of another word than the one written
//!   last, and any with DCACHE1 on, which may keep what was written
//! - reserved bits, and accesses of the registers narrower than a word: they
//!   are "accessible through 32-bit word single accesses only" (section 52.2).

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};

use crate::aes::cipher::Key;
use crate::{
    Context, Description, Gate, ModelledRegister, Names, PeripheralDescription, Shared,
    instance_index,
};

pub mod reg {
    pub const CR: u32 = 0x000;
    pub const PRIVCFGR: u32 = 0x010;
    /// OTFDEC_R1CFGR, the first of the first region's registers.
    pub const R1CFGR: u32 = 0x020;
    /// The distance from the registers of a region to those of the next.
    pub const REGION: u32 = 0x030;
    pub const ISR: u32 = 0x300;
    pub const ICR: u32 = 0x304;
    pub const IER: u32 = 0x308;

    // The registers of a region, from its first.
    pub const CFGR: u32 = 0x00;
    pub const STARTADDR: u32 = 0x04;
    pub const ENDADDR: u32 = 0x08;
    pub const NONCER0: u32 = 0x0C;
    pub const NONCER1: u32 = 0x10;
    pub const KEYR0: u32 = 0x14;
    pub const KEYR3: u32 = 0x20;
}

/// OTFDEC_CR, section 52.6.1.
pub const ENC: u32 = 1 << 0;

// OTFDEC_RxCFGR, section 52.6.3.
pub const REG_EN: u32 = 1 << 0;
pub const CONFIGLOCK: u32 = 1 << 1;
pub const KEYLOCK: u32 = 1 << 2;
pub const MODE: u32 = 0b11 << 4;
pub const KEYCRC: u32 = 0xFF << 8;
pub const REG_VERSION: u32 = 0xFFFF << 16;
/// MODE for the decryption of all reads.
pub const STANDARD: u32 = 0b10 << 4;

// OTFDEC_ISR, section 52.6.12. OTFDEC_ICR and OTFDEC_IER have the same bits.
pub const SEIF: u32 = 1 << 0;
pub const XONEIF: u32 = 1 << 1;
pub const KEIF: u32 = 1 << 2;
const FLAGS: u32 = SEIF | XONEIF | KEIF;

/// The signals that invert as an access to the window of an OCTOSPI sets a
/// flag, which [`Regions::flags`] has.
const EVENTS: [&str; 2] = ["OTFDEC1_EVT", "OTFDEC2_EVT"];

/// One of the registers, with its reset value.
const fn register(name: &'static str, offset: u32, reset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(reset) }
}

/// The registers of an OTFDEC, with the reset values of section 52.6.
pub const REGISTERS: &[ModelledRegister] = &[
    register("CR", reg::CR, 0),
    register("PRIVCFGR", reg::PRIVCFGR, 0),
    register("R1CFGR", 0x20, 0),
    register("R1STARTADDR", 0x24, 0),
    register("R1ENDADDR", 0x28, 0xFFF),
    register("R1NONCER0", 0x2C, 0),
    register("R1NONCER1", 0x30, 0),
    register("R1KEYR0", 0x34, 0),
    register("R1KEYR1", 0x38, 0),
    register("R1KEYR2", 0x3C, 0),
    register("R1KEYR3", 0x40, 0),
    register("R2CFGR", 0x50, 0),
    register("R2STARTADDR", 0x54, 0),
    register("R2ENDADDR", 0x58, 0xFFF),
    register("R2NONCER0", 0x5C, 0),
    register("R2NONCER1", 0x60, 0),
    register("R2KEYR0", 0x64, 0),
    register("R2KEYR1", 0x68, 0),
    register("R2KEYR2", 0x6C, 0),
    register("R2KEYR3", 0x70, 0),
    register("R3CFGR", 0x80, 0),
    register("R3STARTADDR", 0x84, 0),
    register("R3ENDADDR", 0x88, 0xFFF),
    register("R3NONCER0", 0x8C, 0),
    register("R3NONCER1", 0x90, 0),
    register("R3KEYR0", 0x94, 0),
    register("R3KEYR1", 0x98, 0),
    register("R3KEYR2", 0x9C, 0),
    register("R3KEYR3", 0xA0, 0),
    register("R4CFGR", 0xB0, 0),
    register("R4STARTADDR", 0xB4, 0),
    register("R4ENDADDR", 0xB8, 0xFFF),
    register("R4NONCER0", 0xBC, 0),
    register("R4NONCER1", 0xC0, 0),
    register("R4KEYR0", 0xC4, 0),
    register("R4KEYR1", 0xC8, 0),
    register("R4KEYR2", 0xCC, 0),
    register("R4KEYR3", 0xD0, 0),
    register("ISR", reg::ISR, 0),
    register("ICR", reg::ICR, 0),
    register("IER", reg::IER, 0),
];

/// The bits of an address that tell its region: "the first 12 bits (LSB) and
/// the last 4 bits (MSB) are ignored" (section 52.6.4).
const PAGE: u32 = 0x0FFF_F000;

/// A region, as its registers have it.
#[derive(Clone, Copy, Debug, Default)]
struct Region {
    /// OTFDEC_RxCFGR.
    cfgr: u32,
    start: u32,
    end: u32,
    nonce: [u32; 2],
    key: [u32; 4],
    /// How many of the key registers were written in their order.
    written: usize,
}

impl Region {
    /// The word of the keystream for the word at `addr`, in the region with the
    /// index `index`: section 52.3.4.
    fn keystream(&self, index: u32, addr: u32) -> u32 {
        let mut words = [0; 8];
        words[..4].copy_from_slice(&self.key);
        let key = Key { words, is_long: false };
        let version = self.cfgr >> 16;
        let iv = [self.nonce[1], self.nonce[0], version, index << 28 | addr >> 4];
        let block = key.ctr(iv, [0; 4]).output.expect("CTR has an output");
        // The highest word of a block is that of the highest address.
        block[3 - (addr >> 2 & 3) as usize]
    }

    /// Write the key register `number`. KEYCRC is there once all were written
    /// in their order (section 52.6.3).
    fn key_write(&mut self, number: usize, value: u32) {
        self.key[number] = value;
        self.written = match number {
            0 => 1,
            _ if number == self.written => number + 1,
            _ => 0,
        };
        self.cfgr &= !KEYCRC;
        if self.written == 4 {
            self.cfgr |= u32::from(key_crc(self.key)) << 8;
        }
    }
}

/// The CRC of a key: the source code of section 52.5.4.
fn key_crc(key: [u32; 4]) -> u8 {
    let strobes = [0, 0x03, 0x18, 0xC0];
    (0..4).fold(0, |crc: u8, word| {
        let mask = match word {
            0 => 0xAA55_AA55,
            _ => u32::from_be_bytes([strobes[word], crc, strobes[word], crc]),
        };
        let value = key[word] ^ mask;
        let crc = (0..32).rev().fold(0_u8, |crc, bit| {
            let is_set = crc >> 7 != (value >> bit & 1) as u8;
            crc << 1 ^ if is_set { 0x07 } else { 0 }
        });
        crc ^ 0x55
    })
}

/// What an OTFDEC makes of the accesses to its OCTOSPI's window.
#[derive(Clone, Debug, Default)]
pub struct Regions {
    regions: [Region; 4],
    encrypts: bool,
    /// The word that was written last with ENC, and its address.
    plain: Option<(u32, u32)>,
    /// The flags of OTFDEC_ISR that an access has set since the OTFDEC took
    /// them.
    flags: u32,
}

impl Regions {
    /// Lose the keys and their CRCs, as a confirmed tamper has them erased.
    ///
    /// Section 3.9.3: "all OTFDEC keys are erased and encrypted regions are
    /// read as zero until the OTFDEC is properly initialized again."
    pub fn keys_erase(&mut self) {
        for region in &mut self.regions {
            (region.key, region.written) = ([0; 4], 0);
            region.cfgr &= !KEYCRC;
        }
    }

    /// Whether ENC cuts the bus off from the OCTOSPI.
    pub fn encrypts(&self) -> bool {
        self.encrypts
    }

    /// Whether reads of `addr` are decrypted.
    pub fn decrypts(&self, addr: u32) -> Result<bool, PeripheralFault> {
        Ok(self.find(addr)?.is_some())
    }

    /// The enabled region that `addr` is in, and its index.
    fn find(&self, addr: u32) -> Result<Option<(u32, Region)>, PeripheralFault> {
        let mut found = None;
        for (index, region) in (0..).zip(&self.regions).filter(|(_, r)| r.cfgr & REG_EN != 0) {
            if region.end < region.start {
                return undefined("a region of an OTFDEC that ends before it starts");
            }
            if !(region.start..=region.end).contains(&(addr & PAGE)) {
                continue;
            }
            match region.cfgr & MODE {
                STANDARD => {}
                MODE => return unmodelled("an OTFDEC's enhanced encryption (MODE at 11)"),
                _ => return undefined("a region of an OTFDEC with a reserved MODE"),
            }
            if found.replace((index, *region)).is_some() {
                return undefined("regions of an OTFDEC that overlap");
            }
        }
        Ok(found)
    }

    /// What a read of `size` bytes at `addr`, up to a word, gives, for which
    /// the memory has `value`.
    pub fn decrypt(&mut self, addr: u32, size: u32, value: u32) -> Result<u32, PeripheralFault> {
        let Some((index, region)) = self.find(addr)? else { return Ok(value) };
        if region.cfgr & KEYCRC == 0 {
            self.flags |= KEIF;
            return Ok(0);
        }
        let stream = region.keystream(index, addr) >> (8 * (addr & 3));
        Ok(value ^ stream & u32::MAX >> (32 - 8 * size))
    }

    /// Take a write of the word `value` to `addr` with ENC set.
    pub fn plain_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Result<(), PeripheralFault> {
        self.encrypted_check(addr, size)?;
        self.plain = Some((addr, value));
        Ok(())
    }

    /// Read the word that was written to `addr` with ENC set, encrypted.
    pub fn cipher_read(&mut self, addr: u32, size: Size) -> Result<u32, PeripheralFault> {
        self.encrypted_check(addr, size)?;
        match self.plain {
            // The keystream is the same both ways.
            Some((written, value)) if written == addr => self.decrypt(addr, 4, value),
            _ => undefined("a read of a word that was not written last with OTFDEC_CR's ENC set"),
        }
    }

    /// Refuse what the manual has no result for with ENC set.
    fn encrypted_check(&self, addr: u32, size: Size) -> Result<(), PeripheralFault> {
        if size != Size::Word {
            return unmodelled(
                "an access with OTFDEC_CR's ENC set that is not of a word, as a fetch is",
            );
        }
        match self.find(addr)? {
            Some(_) => Ok(()),
            None => {
                undefined("an access outside the regions of an OTFDEC with OTFDEC_CR's ENC set")
            }
        }
    }
}

/// How an OCTOSPI's model tells its OTFDEC of the flags that an access sets.
#[derive(Clone, Debug)]
pub struct Event {
    /// Which of the OTFDECs it is, from 0.
    index: usize,
    gate: Gate,
    driver: DriverId,
    is_high: bool,
}

impl Event {
    /// That for the OCTOSPI, and so the OTFDEC, with the number `index`, from
    /// 0.
    pub fn new(index: usize, cx: &mut Context) -> Event {
        let net = cx.signal(EVENTS[index]);
        let driver = cx.sim.driver_add(net, Electrical::PLACEHOLDER);
        cx.sim.drive(driver, Drive::Low);
        let gate = cx.gate(&format!("OTFDEC{}", index + 1));
        Event { index, gate, driver, is_high: false }
    }

    /// Refuse an access to a region at `addr` while the OTFDEC has no clock, of
    /// which the manual says nothing.
    pub fn clock_check(&self, addr: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let is_on = self.gate.is_on(cx);
        if !is_on && cx.shared::<Shared>().u5.otfdecs[self.index].find(addr)?.is_some() {
            return unmodelled("a region of an OTFDEC with its clock disabled in RCC");
        }
        Ok(())
    }

    /// Tell the OTFDEC of flags that an access has set.
    pub fn pass_on(&mut self, cx: &mut BusCx) {
        if cx.shared::<Shared>().u5.otfdecs[self.index].flags != 0 {
            self.is_high = !self.is_high;
            cx.drive(self.driver, if self.is_high { Drive::High } else { Drive::Low });
        }
    }
}

/// Add an OTFDEC.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("an OTFDEC has one interrupt") };
    let index = instance_index(&description.name);
    let regs = Regs {
        index,
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        event: cx.signal(EVENTS[index]),
        isr: 0,
        ier: 0,
    };
    let last = description.base + description.size - 1;
    cx.builder.peripheral(&description.name, description.base, last, Async::new(regs, behaviour));
}

/// Take the flags that the accesses to the window set.
async fn behaviour(cx: Cx<Regs>) {
    cx.access(|regs, bus| {
        bus.shared_mut::<Shared>().u5.otfdecs[regs.index] = Regions::default();
    });
    let event = cx.regs(|regs| regs.event);
    loop {
        cx.changed(event).await;
        cx.access(Regs::flags_take);
    }
}

/// An OTFDEC's registers. Those of the regions are in [`Shared`].
#[derive(Clone)]
pub struct Regs {
    /// Which of the OTFDECs it is, from 0.
    index: usize,
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    event: NetId,
    isr: u32,
    ier: u32,
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// The region with the register at `offset`, and that register from the
/// region's first.
fn region_at(offset: u32) -> Option<(usize, u32)> {
    let offset = offset.checked_sub(reg::R1CFGR)?;
    let (region, register) = (offset / reg::REGION, offset % reg::REGION);
    (region < 4 && register <= reg::KEYR3).then_some((region as usize, register))
}

impl Regs {
    fn flags_take(&mut self, cx: &mut BusCx) {
        self.isr |= std::mem::take(&mut cx.shared_mut::<Shared>().u5.otfdecs[self.index].flags);
    }

    /// The offset of an access of `size` at `addr`.
    fn offset(&self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if !self.gate.is_on(cx) {
            return unmodelled("an OTFDEC with its clock disabled in RCC");
        }
        match size {
            Size::Word => Ok(addr - self.base),
            _ => unmodelled("an access to an OTFDEC narrower than a word"),
        }
    }

    fn region_read(&mut self, region: &Region, register: u32) -> u32 {
        match register {
            reg::CFGR => region.cfgr,
            reg::STARTADDR => region.start,
            reg::ENDADDR => region.end | 0xFFF,
            reg::NONCER0 => region.nonce[0],
            reg::NONCER1 => region.nonce[1],
            // Section 52.3.6: "Illegal read to OTFDEC_RxKEYR registers".
            _ => {
                self.isr |= SEIF;
                0
            }
        }
    }

    fn region_write(
        &mut self,
        region: &mut Region,
        register: u32,
        value: u32,
    ) -> Result<(), PeripheralFault> {
        // CONFIGLOCK sets KEYLOCK too.
        let lock = if register >= reg::KEYR0 { KEYLOCK } else { CONFIGLOCK };
        if region.cfgr & lock != 0 {
            self.isr |= SEIF;
            return Ok(());
        }
        match register {
            reg::CFGR => return cfgr_write(region, value),
            reg::STARTADDR => region.start = value & PAGE,
            reg::ENDADDR => region.end = value & PAGE,
            reg::NONCER0 => region.nonce[0] = value,
            reg::NONCER1 => region.nonce[1] = value,
            _ => region.key_write((register - reg::KEYR0) as usize / 4, value),
        }
        Ok(())
    }
}

/// Write OTFDEC_RxCFGR of a region that is not locked.
fn cfgr_write(region: &mut Region, value: u32) -> Result<(), PeripheralFault> {
    if value & !(REG_VERSION | KEYCRC | MODE | KEYLOCK | CONFIGLOCK | REG_EN) != 0 {
        return unmodelled("a reserved bit of OTFDEC_RxCFGR");
    }
    if (region.cfgr ^ value) & MODE != 0 {
        if region.cfgr & KEYLOCK != 0 {
            return undefined("changing MODE of a region of an OTFDEC with KEYLOCK set");
        }
        // Section 52.6.3: "When either of the MODE bits are changed, the region
        // key and associated CRC are zeroed."
        (region.key, region.written) = ([0; 4], 0);
        region.cfgr &= !KEYCRC;
    }
    // KEYCRC is read-only, and the locks are only ever set. "Setting this bit
    // forces KEYLOCK bit to 1."
    let forced = if value & CONFIGLOCK != 0 { KEYLOCK } else { 0 };
    region.cfgr = value & !KEYCRC | region.cfgr & (KEYCRC | KEYLOCK) | forced;
    Ok(())
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match self.offset(addr, size, cx)? {
            reg::CR => Ok(cx.shared::<Shared>().u5.otfdecs[self.index].encrypts.into()),
            // Write-only, or kept by what takes the accesses before the model.
            reg::PRIVCFGR | reg::ICR => Ok(0),
            reg::ISR => {
                self.flags_take(cx);
                Ok(self.isr)
            }
            reg::IER => Ok(self.ier),
            offset => {
                let Some((index, register)) = region_at(offset) else {
                    return Err(self.names.no_model(offset));
                };
                let region = cx.shared::<Shared>().u5.otfdecs[self.index].regions[index];
                Ok(self.region_read(&region, register))
            }
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let offset = self.offset(addr, size, cx)?;
        match offset {
            reg::CR if value & !ENC != 0 => unmodelled("a reserved bit of OTFDEC_CR"),
            reg::CR => {
                let regions = &mut cx.shared_mut::<Shared>().u5.otfdecs[self.index];
                regions.encrypts = value & ENC != 0;
                regions.plain = None;
                Ok(())
            }
            // Kept elsewhere, or read-only.
            reg::PRIVCFGR | reg::ISR => Ok(()),
            reg::ICR | reg::IER if value & !FLAGS != 0 => {
                unmodelled("a reserved bit of OTFDEC_ICR or OTFDEC_IER")
            }
            reg::ICR => {
                self.flags_take(cx);
                self.isr &= !value;
                Ok(())
            }
            reg::IER => {
                self.ier = value;
                Ok(())
            }
            offset => {
                let Some((index, register)) = region_at(offset) else {
                    return Err(self.names.no_model(offset));
                };
                let mut region = cx.shared::<Shared>().u5.otfdecs[self.index].regions[index];
                self.region_write(&mut region, register, value)?;
                cx.shared_mut::<Shared>().u5.otfdecs[self.index].regions[index] = region;
                Ok(())
            }
        }
    }
}

impl Registers for Regs {
    /// Table 490: each flag with its enable bit requests the one interrupt.
    fn interrupts(&self, _: u64) -> u64 {
        if self.isr & self.ier != 0 { 1 << self.irq } else { 0 }
    }

    /// The function gives the regions their reset values as it starts again.
    fn reset_alone(&mut self, initial: &Self, _: &mut BusCx) -> Result<(), PeripheralFault> {
        self.clone_from(initial);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
