//! The graphic MMU of the STM32U599 and STM32U5A9, GFXMMU or Chrom-GRC: RM0456
//! rev 7 chapter 21.
//!
//! It shows a memory as four virtual buffers of 1024 lines, from 0x2400_0000
//! on. A line has 192 or 256 blocks of 16 bytes, of which a look-up table says
//! which are in the memory, and where. So a round display needs no memory for
//! what it does not show. A write to another block is ignored, and a read gives
//! GFXMMU_DVR.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): an access to
//! a virtual buffer waits while the GFXMMU makes it, as a bus master, in the
//! memory. That takes no time of its own.
// TODO: measure on hardware how long an access through the GFXMMU takes, which
// no document says.
//!
//! # The cache
//!
//! It has three lines of 16 bytes. Whether an access is cacheable depends on
//! "the attributes of the master request" unless GFXMMU_CR has FC set, and the
//! model does not hear those of the core. So it does as [`crate::dcache`]:
//! every access reaches the memory at once, and it notes which blocks the cache
//! may hold. What the cache would answer or leave in another way is a fault:
//!
//! - an access that goes past the cache to a block that the core has written,
//!   and that was not flushed since
//! - one of the core's to a block that the cache holds, and that something else
//!   has written since through the GFXMMU
//! - an invalidation, or clearing CE, before what was written is flushed.
//!
//! It does not notice what reads or writes the memory without the GFXMMU. It
//! takes the accesses of the core for cacheable, and those of other bus masters
//! only with FC, as the cache "must not be used together with DMA2D or LTDC".
//! Without FC, a miss evicts all lines (section 21.4.3). With it, the model has
//! a miss evict the line that was used the longest ago. The prefetch has no
//! effect.
//!
//! # Where the manual leaves something open
//!
//! - An overflow is flagged for a block that the table has as valid, and the
//!   access goes to the address without its carry, as figure 99 has it.
//! - An error on the bus is one for who asked too.
//! - FF and FI are done at once.
//! - The accesses in the memory have the rights of GFXMMUSEC and GFXMMUPRIV.
// TODO: measure these on hardware.
//!
//! Not modelled, and a fault: the lines from 1024 on that a buffer with 192
//! blocks has addresses for, accesses to the registers narrower than a word,
//! and reserved bits.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};

use crate::gate::Gate;
use crate::{
    Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, gtzc, master,
    trustzone,
};

mod cache;

use cache::Cache;

pub mod reg {
    pub const CR: u32 = 0x00;
    pub const SR: u32 = 0x04;
    pub const FCR: u32 = 0x08;
    pub const CCR: u32 = 0x0C;
    pub const DVR: u32 = 0x10;
    /// GFXMMU_B0CR, which those of the other buffers follow.
    pub const B0CR: u32 = 0x20;
    /// GFXMMU_LUT0L, which GFXMMU_LUT0H and the other lines follow.
    pub const LUT: u32 = 0x1000;
    /// The end of the look-up table.
    pub const END: u32 = 0x3000;
}

// GFXMMU_CR, section 21.6.1.
/// B0OIE to B3OIE and AMEIE, which are where GFXMMU_SR and GFXMMU_FCR have
/// their flags.
pub const INTERRUPTS: u32 = 0b1_1111;
pub const AMEIE: u32 = 1 << 4;
pub const BM192: u32 = 1 << 6;
pub const CE: u32 = 1 << 7;
pub const CL: u32 = 1 << 8;
pub const CLB: u32 = 0b11 << 9;
pub const FC: u32 = 1 << 11;
pub const PD: u32 = 1 << 12;
pub const OC: u32 = 1 << 16;
pub const OB: u32 = 1 << 17;
const CR_BITS: u32 = INTERRUPTS | BM192 | CE | CL | CLB | FC | PD | OC | OB;

/// GFXMMU_SR, section 21.6.2.
pub const AMEF: u32 = 1 << 4;

// GFXMMU_CCR, section 21.6.4.
pub const FF: u32 = 1 << 0;
pub const FI: u32 = 1 << 1;

// An entry of the look-up table: sections 21.6.10 and 21.6.11.
pub const EN: u32 = 1 << 0;
const LOW_BITS: u32 = 0x00FF_FF01;
const HIGH_BITS: u32 = 0x003F_FFF0;
/// The least offset of a line, whose first block is the first of the buffer and
/// the last of the line.
const LEAST_OFFSET: i32 = -255 * BLOCK as i32;

/// The virtual buffers, each of 4 Mbytes: figures 5 and 98.
pub const WINDOW: u32 = 0x2400_0000;
pub const WINDOW_SIZE: u32 = 16 << 20;
const BUFFER: u32 = 4 << 20;
const LINES: usize = 1024;
const BLOCK: u32 = 16;
/// PBBA of GFXMMU_BxCR: where the 8 Mbytes are that have the buffer.
const BASE: u32 = 0xFF80_0000;

const fn register(name: &'static str, offset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(0) }
}

/// The registers of the model, with the reset values of section 21.6.
pub const REGISTERS: &[ModelledRegister] = &[
    register("CR", reg::CR),
    register("SR", reg::SR),
    register("FCR", reg::FCR),
    register("CCR", reg::CCR),
    register("DVR", reg::DVR),
    register("B0CR", reg::B0CR),
    register("B1CR", reg::B0CR + 4),
    register("B2CR", reg::B0CR + 8),
    register("B3CR", reg::B0CR + 12),
];

/// Whether `address`, outside the secure aliases, is in a virtual buffer.
pub(crate) fn is_virtual(address: u32) -> bool {
    (WINDOW..WINDOW + WINDOW_SIZE).contains(&address)
}

/// Add the GFXMMU, with its virtual buffers.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("the GFXMMU has an interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        irq,
        gate: cx.gate(name),
        cr: 0,
        sr: 0,
        dvr: 0,
        buffers: [0; 4],
        table: vec![Some([0; 2]); LINES],
        losses: 0,
        low: 0,
        cache: Cache::default(),
        target: 0,
    };
    let last = description.base + description.size - 1;
    let id = cx.builder.peripheral(name, description.base, last, Async::new(regs, behaviour));
    let alias = trustzone::alias(WINDOW).filter(|_| cx.trustzone);
    for first in [Some(WINDOW), alias].into_iter().flatten() {
        cx.builder.claim(id, first, first + (WINDOW_SIZE - 1));
    }
}

/// Make the accesses to the virtual buffers in the memory.
async fn behaviour(cx: Cx<Regs>) {
    loop {
        let access = cx.deferred().await;
        let target = cx.regs(|regs| regs.target);
        let source = gtzc::GFXMMU_MEMORY;
        let answer = master::data_access(&cx, source, target, access.size, access.write).await;
        if answer.is_none() {
            cx.regs(|regs| regs.sr |= AMEF);
        }
        let answer = answer.ok_or(PeripheralFault::BadDataAddress { addr: access.addr });
        cx.answer(access, answer);
    }
}

/// What a line of the look-up table is that was not written since.
const LOST: &str =
    "an entry of the look-up table of the GFXMMU that a Stop mode lost (PWR_CR2 GPRAMPDS)";

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// The GFXMMU's registers.
#[derive(Clone)]
struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    gate: Gate,
    cr: u32,
    sr: u32,
    dvr: u32,
    /// GFXMMU_B0CR to GFXMMU_B3CR.
    buffers: [u32; 4],
    /// GFXMMU_LUTxL and GFXMMU_LUTxH of each line, which are unknown once a
    /// Stop mode switched their memory off.
    table: Vec<Option<[u32; 2]>>,
    /// `gfxmmu_ram_losses` of [`State`](crate::u5::State) as it saw it last.
    losses: u32,
    /// What was written to a GFXMMU_LUTxL last, which a write of a GFXMMU_LUTxH
    /// puts into the table with it (section 21.4.2).
    low: u32,
    cache: Cache,
    /// Where in the memory the access is that waits for its answer.
    target: u32,
}

/// What the table says of an address in a virtual buffer.
#[derive(Clone, Copy, Debug)]
struct Found {
    buffer: usize,
    /// Where it is in the memory.
    target: u32,
    overflows: bool,
}

impl Regs {
    fn check(&mut self, size: Size, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            let what = "the GFXMMU with its clock disabled in RCC_AHB1ENR";
            return Err(PeripheralFault::Unmodelled { what });
        }
        let losses = cx.shared::<Shared>().u5.gfxmmu_ram_losses;
        if std::mem::replace(&mut self.losses, losses) != losses {
            self.table.fill(None);
        }
        match size {
            Size::Word => Ok(()),
            _ => undefined("an access to a register of the GFXMMU that is not of a word"),
        }
    }

    /// The block of a virtual buffer at `offset` in the window, if the memory
    /// has it: section 21.4.2.
    fn find(&self, offset: u32) -> Result<Option<Found>, PeripheralFault> {
        let (buffer, offset) = ((offset / BUFFER) as usize, offset % BUFFER);
        let blocks = if self.cr & BM192 != 0 { 192 } else { 256 };
        let (line, block) = (offset / BLOCK / blocks, offset / BLOCK % blocks);
        let Some(entry) = self.table.get(line as usize) else {
            return undefined(
                "a virtual buffer of the GFXMMU beyond its 1024 lines of 192 blocks (192BM)",
            );
        };
        let Some([low, high]) = *entry else { return undefined(LOST) };
        let [_, first, last, _] = low.to_le_bytes().map(u32::from);
        if low & EN == 0 || !(first..=last).contains(&block) {
            return Ok(None);
        }
        // The line offset may be negative: "Carry is not taken into account".
        let place = (high + block * BLOCK) % BUFFER;
        let physical = (self.buffers[buffer] & !BASE) + place;
        Ok(Some(Found {
            buffer,
            target: self.buffers[buffer] & BASE | physical & !BASE | (offset % BLOCK),
            overflows: physical & BASE != 0,
        }))
    }

    /// Take an access to `addr` in a virtual buffer. Returns whether the memory
    /// has it, and it waits for an answer.
    fn window_access(
        &mut self,
        addr: u32,
        writes: bool,
        cx: &mut BusCx,
    ) -> Result<bool, PeripheralFault> {
        self.check(Size::Word, cx)?;
        let Some(Found { buffer, target, overflows }) = self.find(addr - WINDOW)? else {
            return Ok(false);
        };
        cx.defer()?;
        if overflows {
            self.sr |= 1 << buffer;
        }
        let is_locked_out = self.cr & CL != 0 && (self.cr & CLB) >> 9 != buffer as u32;
        let is_forced = self.cr & FC != 0;
        let is_cached = self.cr & CE != 0 && !is_locked_out && (is_forced || !cx.outside());
        let block = target / BLOCK;
        if is_cached {
            self.cache.access(block, buffer, writes, is_forced)?;
        } else {
            self.cache.pass(block, buffer, writes, is_forced)?;
        }
        self.target = target;
        Ok(true)
    }

    fn cr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !CR_BITS != 0 {
            return undefined(
                "a reserved bit of GFXMMU_CR. ACE and ACLB are those of the STM32U5Fx and \
                 STM32U5Gx",
            );
        }
        // "The force caching (FC) bit ... is automatically reset when the cache
        // lock (CL) bit ... is reset" (section 21.4.3).
        let value = if value & CL == 0 { value & !FC } else { value };
        if value & CE == 0 {
            self.cache.invalidate()?;
        }
        self.cr = value;
        Ok(())
    }

    fn ccr_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !(FF | FI) != 0 {
            return undefined("a reserved bit of GFXMMU_CCR");
        }
        if value & FF != 0 {
            self.cache.flush();
        }
        if value & FI != 0 {
            self.cache.invalidate()?;
        }
        Ok(())
    }

    /// Write the look-up table at `offset` from its start.
    fn table_write(&mut self, offset: u32, value: u32) -> Result<(), PeripheralFault> {
        let is_high = offset & 4 != 0;
        // ST's HAL writes a negative offset with all of its sign, and so sets
        // the reserved bits above it.
        let is_negative = is_high && (LEAST_OFFSET..0).contains(&value.cast_signed());
        let value = if is_negative { value & HIGH_BITS | value & (BLOCK - 1) } else { value };
        if value & !(if is_high { HIGH_BITS } else { LOW_BITS }) != 0 {
            return undefined("a reserved bit of the look-up table of the GFXMMU");
        }
        if is_high {
            self.table[offset as usize / 8] = Some([self.low, value]);
        } else {
            self.low = value;
        }
        Ok(())
    }
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if is_virtual(addr) {
            let waits = self.window_access(addr, false, cx)?;
            // The bytes of GFXMMU_DVR on their lanes of the bus.
            return Ok(if waits { 0 } else { self.dvr >> (8 * (addr % 4)) & mask(size) });
        }
        self.check(size, cx)?;
        let offset = addr - self.base;
        match offset {
            reg::CR => Ok(self.cr),
            reg::SR => Ok(self.sr),
            reg::FCR | reg::CCR => Ok(0),
            reg::DVR => Ok(self.dvr),
            0x20..0x30 => Ok(self.buffers[(offset - reg::B0CR) as usize / 4]),
            reg::LUT..reg::END => {
                let entry = (offset - reg::LUT) as usize / 4;
                match self.table[entry / 2] {
                    Some(line) => Ok(line[entry % 2]),
                    None => undefined(LOST),
                }
            }
            _ => Err(self.names.no_model(offset)),
        }
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if is_virtual(addr) {
            return self.window_access(addr, true, cx).map(|_| ());
        }
        self.check(size, cx)?;
        let offset = addr - self.base;
        match offset {
            reg::CR => self.cr_write(value),
            reg::SR => Ok(()),
            reg::FCR if value & !INTERRUPTS != 0 => undefined("a reserved bit of GFXMMU_FCR"),
            reg::FCR => {
                self.sr &= !value;
                Ok(())
            }
            reg::CCR => self.ccr_write(value),
            reg::DVR => {
                self.dvr = value;
                Ok(())
            }
            0x20..0x30 if !value.is_multiple_of(BLOCK) => {
                undefined("a reserved bit of a GFXMMU_BxCR")
            }
            0x20..0x30 => {
                self.buffers[(offset - reg::B0CR) as usize / 4] = value;
                Ok(())
            }
            reg::LUT..reg::END => self.table_write(offset - reg::LUT, value),
            _ => Err(self.names.no_model(offset)),
        }
    }
}

/// The bits of an access of `size`.
fn mask(size: Size) -> u32 {
    u32::MAX >> (32 - 8 * size.bytes())
}

impl Registers for Regs {
    fn interrupts(&self, _: u64) -> u64 {
        u64::from(self.sr & self.cr & INTERRUPTS != 0) << self.irq
    }

    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        self.clone_from(initial);
        self.losses = cx.shared::<Shared>().u5.gfxmmu_ram_losses;
    }
}

#[cfg(test)]
mod tests;
