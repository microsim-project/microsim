//! The flash memory interface of the STM32F4: RM0383 rev 4 chapter 3.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], which take the writes to the flash too, and the function runs
//! each operation. It has the flash closed meanwhile: an access of the core
//! waits until the operation is over, as "any attempt to read the flash memory
//! on STM32F4xx while it is being written or erased, causes the bus to stall"
//! (section 3.5). A write waits too, and then starts the next operation, as on
//! an STM32F411RET6.
//!
//! # Reading
//!
//! FLASH_ACR's LATENCY sets the wait states of a flash read, which limit HCLK
//! by the supply voltage (table 5): see [`crate::clocks::FlashLimits::F4`] and
//! [`crate::supply`]. The check works both ways: RCC refuses to raise HCLK
//! beyond what LATENCY allows, and FLASH refuses to lower LATENCY below what
//! HCLK needs. What the wait states cost the core, and what the prefetch and
//! the caches save of it, is in [`art`]. A bus master does not wait.
//!
//! "The prefetch buffer must be disabled when
//! the supply voltage is below 2.1 V" (section 3.4.1), so setting PRFTEN there
//! is a fault. ICRST and DCRST "can be written only when" their cache "is
//! disabled" (section 3.8.1), and setting one with its cache enabled is a
//! fault. ICRST is write-only, and reads 0.
//!
//! # Programming and erasing
//!
//! The two keys in FLASH_KEYR unlock FLASH_CR (section 3.5.1). With PG set, a
//! write of the core to the main flash or to the OTP area programs a byte, a
//! half-word or a word, as PSIZE has it (section 3.5.4). STRT erases the sector
//! SNB with SER set, or all of the main flash with MER (section 3.5.3). BSY is
//! set until the operation is over, which takes the chip's tprog, tERASE or
//! tME, by PSIZE (DS10314 rev 8 table 45). Then EOP is set if EOPIE is. One
//! write of FLASH_CR may select an erase and start it, and with PG set a write
//! programs while SER is set too: an STM32F411RET6 does both.
//!
//! An operation that the chip refuses sets PGSERR, PGPERR or WRPERR at once,
//! and OPERR if ERRIE is set. A write with more than one error sets the flag of
//! each, as on an STM32F411RET6. PGAERR never rises: no access of at most 32
//! bits crosses a row of 128 bits, as the core splits one that is not aligned.
//!
//! Programming clears bits: "writing '1' requires a flash memory erase
//! operation". A 1 where the flash has a 0 leaves the 0, and an STM32F411RET6
//! sets no flag for it.
//!
//! The OTP area has 16 blocks of 32 bytes and a lock byte for each (section
//! 3.7). A block whose lock byte is 0 is not programmed, and sets WRPERR. A
//! lock byte other than 0x00 and 0xFF is a fault.
//!
//! # Option bytes
//!
//! They are at 0x1FFF_C000 and 0x1FFF_C008, where firmware can read them (table
//! 8). Every reset loads them into FLASH_OPTCR. To change them, firmware
//! unlocks that with two keys in FLASH_OPTKEYR, writes it and sets OPTSTRT,
//! which programs what it holds (section 3.6.2). The write that sets OPTSTRT
//! may change an option too, as on an STM32F411RET6. WDG_SW takes effect at the
//! next reset: see [`crate::iwdg`].
//!
//! A sector whose nWRP is 0 is neither programmed nor erased, and with any such
//! sector the main flash is not erased. WRPERR is set instead (section 3.6.4).
//! The two go by different bits on an STM32F411RET6. An erase goes by
//! FLASH_OPTCR, also before OPTSTRT has programmed what it holds. Programming
//! goes by the option bytes, from the end of OPTSTRT's operation, without a
//! reset.
//!
//! RDP, the read protection, keeps out debuggers, and code when the chip boots
//! from another memory than the flash (section 3.6.3). A test is not a
//! debugger. It reads the flash as it is. Taking back level 1 erases the main
//! flash first. No option can be programmed at level 2.
//!
//! The documents do not say how long the option bytes take. The model has them
//! take an erase of 16 KB and the programming of two words, 0.40 s typically
//! with PSIZE x8. That is what an STM32F411RET6 took.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - a wrong key, which is a bus error, and a key while FLASH_CR is unlocked
//! - PSIZE beyond what the supply allows (table 6), which "may lead to
//!   unpredicted results", and an erase by 64 bits, which needs the external
//!   VPP, or a byte or half-word written with that PSIZE. A word sets PGSERR,
//!   as on an STM32F411RET6 without VPP
//! - an operation with HCLK below 1 MHz (section 3.5)
//! - STRT with neither SER nor MER, "an unpredictable behavior", which leaves
//!   BSY set on an STM32F411RET6 until a reset, and with both, which starts a
//!   mass erase by section 3.5.3 and sets WRPERR by section 3.6.4
//! - STRT in the write that locks FLASH_CR
//! - a write to the flash with both PG and MER set, through its addresses from
//!   0, or by a DMA
//! - a reset during an operation, after which "the contents of the flash memory
//!   are not guaranteed"
//! - OPTSTRT in the write that locks FLASH_OPTCR
//! - the brown-out reset (BOR_LEV) and PCROP (SPRMOD)
//! - programming an option at level 2 of the read protection, and taking back
//!   level 1 with a sector under write protection, or before a reset loaded it
//!
//! The caches save time but hold no data, so firmware that reads a sector it
//! has erased without a reset of the caches (section 3.5.4) reads what is in
//! the flash. The factory's words, such as the unique ID, can be read during an
//! operation.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Deferred, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Size};
use microsim_core::sim::{Time, first};

use super::OPTION_KEYS;
use crate::rcc::lanes;
use crate::{
    BootMemory, Context, Description, LoadedOptions, ModelledRegister, Names,
    PeripheralDescription, Shared, supply,
};

mod art;

pub mod reg {
    pub const ACR: u32 = 0x00;
    pub const KEYR: u32 = 0x04;
    pub const OPTKEYR: u32 = 0x08;
    pub const SR: u32 = 0x0C;
    pub const CR: u32 = 0x10;
    pub const OPTCR: u32 = 0x14;
}

// FLASH_ACR, section 3.8.1.
const LATENCY: u32 = 0b1111;
const PRFTEN: u32 = 1 << 8;
const ICEN: u32 = 1 << 9;
const DCEN: u32 = 1 << 10;
const ICRST: u32 = 1 << 11;
const DCRST: u32 = 1 << 12;

// Section 3.8.2.
pub const KEYS: [u32; 2] = [0x4567_0123, 0xCDEF_89AB];

// FLASH_SR, section 3.8.4.
pub const EOP: u32 = 1 << 0;
pub const OPERR: u32 = 1 << 1;
pub const WRPERR: u32 = 1 << 4;
pub const PGAERR: u32 = 1 << 5;
pub const PGPERR: u32 = 1 << 6;
pub const PGSERR: u32 = 1 << 7;
pub const RDERR: u32 = 1 << 8;
pub const BSY: u32 = 1 << 16;
const SR_BITS: u32 = EOP | OPERR | WRPERR | PGAERR | PGPERR | PGSERR | RDERR | BSY;

// FLASH_CR, section 3.8.5.
pub const PG: u32 = 1 << 0;
pub const SER: u32 = 1 << 1;
pub const MER: u32 = 1 << 2;
pub const SNB: u32 = 0b1111 << 3;
pub const PSIZE: u32 = 0b11 << 8;
pub const STRT: u32 = 1 << 16;
pub const EOPIE: u32 = 1 << 24;
pub const ERRIE: u32 = 1 << 25;
pub const LOCK: u32 = 1 << 31;
const CR_BITS: u32 = PG | SER | MER | SNB | PSIZE | STRT | EOPIE | ERRIE | LOCK;

// FLASH_OPTCR, section 3.8.6.
pub const OPTLOCK: u32 = 1 << 0;
pub const OPTSTRT: u32 = 1 << 1;
const BOR_LEV: u32 = 0b11 << 2;
const WDG_SW: u32 = 1 << 5;
const RDP: u32 = 0xFF << 8;
const NWRP: u32 = 0xFF << 16;
const SPRMOD: u32 = 1 << 31;
/// The option bytes in FLASH_OPTCR.
const OPTIONS: u32 = !(OPTLOCK | OPTSTRT);
/// Bits 1:0 of the option bytes themselves, which are not used. Table 9 has
/// them as 0x1, and an STM32F411RET6 reads 0x3.
const OPTIONS_UNUSED: u32 = 0b11;
/// Its reserved bits, 30:24 and 4. The manual has them "kept cleared", and yet
/// gives a reset value of 0x0FFF_AAED, with 27:24 set, as an STM32F411RET6
/// reads it.
const OPTCR_RESERVED: u32 = 0x7F00_0010;
const OPTCR_RESERVED_SET: u32 = 0x0F00_0000;

/// The values of RDP for the levels 0 and 2, table 9. Others are level 1.
const LEVEL_0: u32 = 0xAA << 8;
const LEVEL_2: u32 = 0xCC << 8;

/// The option bytes, table 8. The user options are the lower half-word of the
/// first word, and the write protection that of the third.
pub const OPTION_BYTES: u32 = 0x1FFF_C000;

/// The lowest supply that the prefetch works at, in microvolts.
const PREFETCH_MIN: i64 = 2_100_000;

/// The lowest supply in microvolts for each PSIZE but 64 bits: table 6 and
/// DS10314 rev 8 table 45.
const PSIZE_MIN: [i64; 3] = [1_700_000, 2_100_000, 2_700_000];

/// The lowest HCLK in Hz for an operation, section 3.5.
const HCLK_MIN: u64 = 1_000_000;

/// The OTP area, section 3.7: its blocks, and a lock byte for each.
pub const OTP: u32 = 0x1FFF_7800;
const OTP_BLOCK: usize = 32;
const OTP_LOCKS: usize = 16 * OTP_BLOCK;
const OTP_SIZE: usize = OTP_LOCKS + 16;

/// The registers that the model implements.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ACR", offset: reg::ACR, reset: Some(0) },
    ModelledRegister { name: "KEYR", offset: reg::KEYR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "OPTKEYR", offset: reg::OPTKEYR, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(LOCK) },
    ModelledRegister { name: "OPTCR", offset: reg::OPTCR, reset: None },
];

pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("FLASH has one interrupt") };
    let &[user, protection] = cx.options.as_slice() else { panic!("the options are two words") };
    let options = protection << 16 | user | OPTCR_RESERVED_SET | OPTIONS_UNUSED;
    let by_psize = |symbol: &str| ["x8", "x16", "x32"].map(|x| cx.time(&format!("{symbol}({x})")));
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        irq,
        flash: chip.flash,
        times: Times {
            program: cx.time("tprog"),
            sectors: ["tERASE16KB", "tERASE64KB", "tERASE128KB"].map(by_psize),
            all: by_psize("tME"),
        },
        otp: [0xFF; OTP_SIZE],
        options,
        loaded: options,
        optcr: options & OPTIONS | OPTLOCK,
        acr: 0,
        cr: LOCK,
        sr: 0,
        raised_at: 0,
        first_key: false,
        first_option_key: false,
        operation: None,
        busy: false,
        waiting: false,
        interrupted: false,
    };
    cx.shared.loaded = regs.options_for_others(cx.shared.loaded);
    let last = description.base + description.size - 1;
    let peripheral = Async::new(regs, behaviour);
    let id = cx.builder.peripheral(&description.name, description.base, last, peripheral);
    cx.builder.programs(id, "flash");
    cx.builder.wait_states(&["flash"], art::Accelerator::default());
    cx.builder.claim(id, OTP, OTP + (OTP_SIZE as u32 - 1));
    cx.builder.claim(id, OPTION_BYTES, OPTION_BYTES + 15);
}

/// FLASH's behaviour: it runs the operations that the registers start.
async fn behaviour(cx: Cx<Regs>) {
    if cx.regs(|regs| regs.interrupted) {
        cx.fault(PeripheralFault::Undefined {
            what: "the flash's contents after a reset during a program or erase operation",
        });
    }
    loop {
        if let Some(operation) = cx.regs(|regs| regs.operation.take()) {
            run(&cx, operation).await;
            continue;
        }
        // A flag requests the interrupt from the cycle after it rose.
        let request = cx.regs(|regs| regs.raised_at + 1);
        let request = (request > cx.now()).then(|| cx.until(request));
        first(std::iter::once(cx.written()).chain(request)).await;
    }
}

/// Run `operation`, with the flash closed, and answer the access that waited
/// for its end.
async fn run(cx: &Cx<Regs>, mut operation: Operation) {
    if let Operation::Program { addr, size, value } = &mut operation {
        let (addr, size) = (*addr, *size);
        let old = match cx.regs(|regs| regs.otp_word(addr, size)) {
            Some(old) => old,
            None => cx.bus_read(addr, size).await.expect("the flash is open"),
        };
        // Programming clears bits, and sets none.
        *value &= old;
    }
    let end = cx.access(|regs, bus| {
        bus.memory(MemoryRequest::Close(regs.flash.0));
        bus.clock.time_of_edge(bus.cycle) + regs.duration(operation)
    });
    loop {
        let cycle = cx.nets(|_, clock| clock.edge_at_or_after(end));
        if cx.now() >= cycle {
            break;
        }
        first([cx.until(cycle), cx.clock_changed()]).await;
    }
    cx.access(|regs, bus| regs.finish(operation, bus));
    if !cx.regs(|regs| std::mem::take(&mut regs.waiting)) {
        return;
    }
    let access = cx.deferred().await;
    let answer = if cx.access(|regs, bus| regs.is_flash(access.addr, bus)) && access.write.is_none()
    {
        Ok(cx.bus_read(access.addr, access.size).await.expect("the flash is open"))
    } else {
        cx.access(|regs, bus| regs.perform(&access, bus))
    };
    cx.answer(access, answer);
}

/// What the flash does while BSY is set.
#[derive(Clone, Copy, Debug)]
enum Operation {
    Program {
        addr: u32,
        size: Size,
        value: u32,
    },
    /// Erase the sector at `first`, of `size` bytes.
    Sector {
        first: u32,
        size: u32,
    },
    /// Erase the main flash.
    All,
    /// Program the option bytes with these, after an erase of the main flash if
    /// `erase`.
    Options {
        options: u32,
        erase: bool,
    },
}

/// How long the operations take: DS10314 rev 8 table 45.
#[derive(Clone)]
struct Times {
    program: Time,
    /// For sectors of 16, 64 and 128 KB, by PSIZE.
    sectors: [[Time; 3]; 3],
    /// For the main flash, by PSIZE.
    all: [Time; 3],
}

/// The registers of FLASH.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    irq: u32,
    /// Where the main flash is, and its size.
    flash: (u32, u32),
    times: Times,
    /// The OTP area, lock bytes included.
    otp: [u8; OTP_SIZE],
    /// The option bytes, as FLASH_OPTCR has them, and those that the last reset
    /// loaded.
    options: u32,
    loaded: u32,
    /// FLASH_OPTCR.
    optcr: u32,
    acr: u32,
    cr: u32,
    /// FLASH_SR without BSY.
    sr: u32,
    /// The cycle at which a flag of FLASH_SR last rose.
    raised_at: u64,
    /// The first key of the two was written.
    first_key: bool,
    first_option_key: bool,
    /// The operation that was started, until the function takes it.
    operation: Option<Operation>,
    busy: bool,
    /// An access was deferred until the operation is over.
    waiting: bool,
    /// A reset came during an operation.
    interrupted: bool,
}

/// FLASH refusing something it does not model.
fn refused<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

/// FLASH refusing something whose outcome the documents leave open.
fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

/// The offset and the size of sector `number` of a flash of `flash_size` bytes,
/// if it has that sector: table 4.
fn sector(number: u32, flash_size: u32) -> Option<(u32, u32)> {
    const KB: u32 = 1024;
    let (offset, size) = match number {
        0..4 => (number * 16 * KB, 16 * KB),
        4 => (64 * KB, 64 * KB),
        _ => ((number - 4) * 128 * KB, 128 * KB),
    };
    (offset < flash_size).then_some((offset, size))
}

/// The number of the sector that has `offset`.
fn sector_at(offset: u32) -> u32 {
    match offset >> 14 {
        number @ 0..4 => number,
        4..8 => 4,
        _ => 4 + (offset >> 17),
    }
}

impl Regs {
    /// Whether `addr` is in the main flash, or where it shows at 0.
    fn is_flash(&self, addr: u32, cx: &BusCx) -> bool {
        let (start, size) = self.flash;
        let shows = cx.shared::<Shared>().at_zero == BootMemory::Flash;
        shows && addr < size || (start..start + size).contains(&addr)
    }

    /// The SRAM is smaller than the flash, whose addresses from 0 are this
    /// peripheral's, also while the SRAM shows there.
    fn address_check(&self, addr: u32) -> Result<(), PeripheralFault> {
        if addr < self.flash.1 { Err(PeripheralFault::BadDataAddress { addr }) } else { Ok(()) }
    }

    /// Where `addr` is in the OTP area, if it is there.
    fn in_otp(addr: u32) -> Option<usize> {
        let offset = addr.checked_sub(OTP)? as usize;
        (offset < OTP_SIZE).then_some(offset)
    }

    /// What the OTP area has at `addr`, if that is there.
    fn otp_word(&self, addr: u32, size: Size) -> Option<u32> {
        let offset = Regs::in_otp(addr)?;
        let bytes = &self.otp[offset..offset + size.bytes() as usize];
        Some(bytes.iter().rev().fold(0, |word, &byte| word << 8 | u32::from(byte)))
    }

    /// What the option bytes have at `addr`, if that is there.
    fn option_bytes(&self, addr: u32, size: Size) -> Option<Result<u32, PeripheralFault>> {
        let offset = addr.checked_sub(OPTION_BYTES).filter(|offset| *offset < 16)?;
        let (word, byte) = (offset / 8, offset % 8);
        if byte + size.bytes() > 2 {
            return Some(refused("reading a reserved part of the option bytes"));
        }
        let (mask, shift) = lanes(byte, size);
        Some(Ok((self.options >> (16 * word) & mask) >> shift))
    }

    /// The loaded options that others go by, in place of those in `others`.
    fn options_for_others(&self, others: LoadedOptions) -> LoadedOptions {
        LoadedOptions {
            hardware_watchdog: self.loaded & WDG_SW == 0,
            read_protected: self.loaded & RDP != LEVEL_0,
            ..others
        }
    }

    /// Whether `options`, FLASH_OPTCR or the option bytes, have any of
    /// `sectors`, a bit each, under write protection.
    fn is_protected(options: u32, sectors: u32) -> bool {
        !options & sectors << 16 & NWRP != 0
    }

    /// The sectors of the flash, a bit each.
    fn sectors(&self) -> u32 {
        (0..8).filter(|&number| sector(number, self.flash.1).is_some()).map(|n| 1 << n).sum()
    }

    fn psize(&self) -> usize {
        ((self.cr & PSIZE) >> 8) as usize
    }

    // ---- operations ----

    fn duration(&self, operation: Operation) -> Time {
        let by_size = match operation {
            Operation::Program { .. } => return self.times.program,
            Operation::Sector { size: 0x4000, .. } => &self.times.sectors[0],
            Operation::Sector { size: 0x1_0000, .. } => &self.times.sectors[1],
            Operation::Sector { .. } => &self.times.sectors[2],
            Operation::All => &self.times.all,
            Operation::Options { erase, .. } => {
                let first = if erase { self.times.all[self.psize()] } else { Time::ZERO };
                let [program, erase] = [self.times.program, self.times.sectors[0][self.psize()]];
                return first + erase + program + program;
            }
        };
        by_size[self.psize()]
    }

    /// Start an operation, if HCLK and the supply allow it.
    fn start(&mut self, operation: Operation, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if cx.shared::<Shared>().clocks.hclk() < HCLK_MIN {
            return undefined("programming or erasing the flash with HCLK below 1 MHz");
        }
        let Some(&lowest) = PSIZE_MIN.get(self.psize()) else {
            return refused(
                "programming or erasing the flash by 64 bits, which takes an external VPP (PSIZE)",
            );
        };
        if supply::vdd(cx).is_some_and(|vdd| vdd < lowest) {
            return undefined(
                "programming or erasing the flash with a PSIZE beyond what the supply voltage \
                 allows (RM0383 rev 4 table 6)",
            );
        }
        self.operation = Some(operation);
        self.busy = true;
        Ok(())
    }

    /// An operation is over: change the memory, and open the flash again.
    fn finish(&mut self, operation: Operation, cx: &mut BusCx) {
        let (start, size) = self.flash;
        match operation {
            Operation::Program { addr, size, value } => {
                let data = &value.to_le_bytes()[..size.bytes() as usize];
                match Regs::in_otp(addr) {
                    Some(at) => self.otp[at..at + data.len()].copy_from_slice(data),
                    None => cx.memory(MemoryRequest::Program { addr, data: data.to_vec() }),
                }
            }
            Operation::Sector { first, size } => {
                cx.memory(MemoryRequest::Erase { addr: first, len: size });
            }
            Operation::All => cx.memory(MemoryRequest::Erase { addr: start, len: size }),
            Operation::Options { options, erase } => {
                if erase {
                    cx.memory(MemoryRequest::Erase { addr: start, len: size });
                }
                self.options = options;
            }
        }
        cx.memory(MemoryRequest::Open(start));
        self.busy = false;
        self.cr &= !STRT;
        self.optcr &= !OPTSTRT;
        if self.cr & EOPIE != 0 {
            self.raise(EOP, cx);
        }
    }

    fn raise(&mut self, flags: u32, cx: &BusCx) {
        self.sr |= flags;
        self.raised_at = cx.cycle;
    }

    /// An operation does not run, for the reasons that `flags` give.
    fn fail(&mut self, flags: u32, cx: &BusCx) {
        // Section 3.8.4: OPERR "is set only if error interrupts are enabled".
        let error = if self.cr & ERRIE != 0 { OPERR } else { 0 };
        self.raise(flags | error, cx);
    }

    /// The core writes to the flash, or to the OTP area.
    fn flash_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if cx.outside() {
            return refused("a write to the flash by a debugger or a DMA");
        }
        if self.busy {
            return self.defer(cx).map(|_| ());
        }
        let otp = Regs::in_otp(addr);
        if otp.is_none() && addr < self.flash.0 {
            return refused("a write to the flash through its addresses from 0");
        }
        if self.cr & PG != 0 && self.cr & MER != 0 {
            return refused("a write to the flash with both PG and MER set in FLASH_CR");
        }
        let mut errors = 0;
        if self.psize() == 3 {
            if size != Size::Word {
                return refused("a byte or half-word written to the flash with a PSIZE of 64 bits");
            }
            // Without the external VPP.
            errors |= PGSERR;
        } else if size.bytes() != 1 << self.psize() {
            errors |= PGPERR;
        }
        if self.cr & PG == 0 {
            errors |= PGSERR;
        }
        let is_protected = match otp {
            Some(offset) => match self.otp.get(OTP_LOCKS + offset / OTP_BLOCK) {
                Some(0xFF) | None => false,
                Some(0) => true,
                Some(_) => {
                    return undefined("an OTP block whose lock byte is neither 0x00 nor 0xFF");
                }
            },
            None => Regs::is_protected(self.options, 1 << sector_at(addr - self.flash.0)),
        };
        if is_protected {
            errors |= WRPERR;
        }
        if errors != 0 {
            self.fail(errors, cx);
            return Ok(());
        }
        self.start(Operation::Program { addr, size, value }, cx)
    }

    /// STRT is set: start the erase that FLASH_CR selects.
    fn erase(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let operation = match self.cr & (SER | MER) {
            0 => return undefined("FLASH_CR's STRT with neither SER nor MER set"),
            SER => {
                let number = (self.cr & SNB) >> 3;
                let found = sector(number, self.flash.1)
                    .filter(|_| !Regs::is_protected(self.optcr, 1 << number));
                let Some((offset, size)) = found else {
                    // Section 3.6.4: also as "the Sector Number SNB field is
                    // not valid".
                    self.fail(WRPERR, cx);
                    return Ok(());
                };
                Operation::Sector { first: self.flash.0 + offset, size }
            }
            MER if Regs::is_protected(self.optcr, self.sectors()) => {
                self.fail(WRPERR, cx);
                return Ok(());
            }
            MER => Operation::All,
            _ => {
                return refused(
                    "FLASH_CR's STRT with both SER and MER set, for which RM0383 rev 4 has a mass \
                     erase in section 3.5.3 and an error in section 3.6.4,",
                );
            }
        };
        self.start(operation, cx)?;
        self.cr |= STRT;
        Ok(())
    }

    // ---- registers ----

    /// Take a new FLASH_ACR.
    fn acr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & !(LATENCY | PRFTEN | ICEN | DCEN | ICRST | DCRST) != 0 {
            return refused("setting a reserved bit of FLASH_ACR");
        }
        let enabled = |cache| (self.acr | value) & cache != 0;
        if value & ICRST != 0 && enabled(ICEN) || value & DCRST != 0 && enabled(DCEN) {
            return refused("a reset of a flash cache that is enabled (FLASH_ACR ICRST or DCRST)");
        }
        if value & PRFTEN != 0 && supply::vdd(cx).is_some_and(|vdd| vdd < PREFETCH_MIN) {
            return refused(
                "the flash prefetch at a supply below 2.1 V (FLASH_ACR PRFTEN, RM0383 rev 4 \
                 section 3.4.1)",
            );
        }
        supply::follow(cx)?;
        cx.shared_mut::<Shared>().clocks.flash_latency_set(value & LATENCY)?;
        let control = value & !ICRST;
        if control != self.acr || value & ICRST != 0 {
            cx.memory(MemoryRequest::WaitStates { addr: self.flash.0, control: value });
        }
        self.acr = control;
        Ok(())
    }

    /// Take a key of `keys`, of which `first` says whether the first came.
    /// Returns whether it was the second.
    fn key(value: u32, keys: [u32; 2], first: &mut bool) -> Result<bool, PeripheralFault> {
        let second = std::mem::replace(first, true);
        if value != keys[usize::from(second)] {
            return refused("a wrong key in FLASH_KEYR or FLASH_OPTKEYR, which is a bus error,");
        }
        *first = !second;
        Ok(second)
    }

    /// Take a key for FLASH_CR, section 3.5.1.
    fn key_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if self.busy || self.cr & LOCK == 0 {
            return refused("a key in FLASH_KEYR while FLASH_CR is not locked");
        }
        if Regs::key(value, KEYS, &mut self.first_key)? {
            self.cr &= !LOCK;
        }
        Ok(())
    }

    /// Take a key for FLASH_OPTCR, section 3.6.2.
    fn option_key_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if self.busy || self.optcr & OPTLOCK == 0 {
            return refused("a key in FLASH_OPTKEYR while FLASH_OPTCR is not locked");
        }
        if Regs::key(value, OPTION_KEYS, &mut self.first_option_key)? {
            self.optcr &= !OPTLOCK;
        }
        Ok(())
    }

    /// Write FLASH_OPTCR, section 3.8.6. A write while it is locked does
    /// nothing.
    fn optcr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.optcr & OPTLOCK != 0 {
            return Ok(());
        }
        if (value ^ self.optcr) & OPTCR_RESERVED != 0 {
            return refused("a change of a reserved bit of FLASH_OPTCR");
        }
        if value & SPRMOD != 0 {
            return refused("the PCROP of the flash (FLASH_OPTCR SPRMOD)");
        }
        if value & OPTSTRT == 0 {
            self.optcr = value;
            return Ok(());
        }
        if value & OPTLOCK != 0 {
            return refused("setting FLASH_OPTCR's OPTSTRT in the write that locks it");
        }
        let options = value & OPTIONS | OPTIONS_UNUSED;
        let erase = self.lifts_protection(options)?;
        self.start(Operation::Options { options, erase }, cx)?;
        self.optcr = value;
        Ok(())
    }

    /// Whether programming the option bytes with `options` takes the read
    /// protection from level 1 to level 0, so that the chip erases the main
    /// flash first: section 3.6.3.
    fn lifts_protection(&self, options: u32) -> Result<bool, PeripheralFault> {
        if options & BOR_LEV != BOR_LEV {
            return refused("the brown-out reset (FLASH_OPTCR BOR_LEV)");
        }
        let [new, programmed, loaded] = [options, self.options, self.loaded].map(|o| o & RDP);
        if programmed == LEVEL_2 || loaded == LEVEL_2 {
            return refused("programming the option bytes at level 2 of the read protection");
        }
        if new != LEVEL_0 || programmed == LEVEL_0 && loaded == LEVEL_0 {
            return Ok(false);
        }
        if programmed == LEVEL_0 || loaded == LEVEL_0 {
            return refused("a second change of the read protection's level without a reset");
        }
        if Regs::is_protected(options, self.sectors()) {
            return refused(
                "the erase that comes with taking back the read protection, with a sector under \
                 write protection (FLASH_OPTCR nWRP)",
            );
        }
        Ok(true)
    }

    /// Write FLASH_CR, section 3.8.5. A write while it is locked does nothing.
    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.cr & LOCK != 0 {
            return Ok(());
        }
        if value & !CR_BITS != 0 {
            return refused("setting a reserved bit of FLASH_CR");
        }
        if value & STRT == 0 {
            self.cr = value;
            return Ok(());
        }
        if value & LOCK != 0 {
            return refused("setting FLASH_CR's STRT in the write that locks it");
        }
        self.cr = value & !STRT;
        self.erase(cx)
    }

    /// Leave an access of the core until the operation is over.
    fn defer(&mut self, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        cx.defer()?;
        self.waiting = true;
        Ok(0)
    }

    /// The access that waited, now that the operation is over.
    fn perform(&mut self, access: &Deferred, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        match access.write {
            Some(value) => self.write(access.addr, access.size, value, cx).map(|()| 0),
            None => self.read(access.addr, access.size, cx),
        }
    }
}

/// FLASH_ACR, FLASH_SR and FLASH_CR take words, half-words and bytes, and
/// FLASH_KEYR words (section 3.8), which the chip's description sees to.
impl MemoryMapped for Regs {
    /// The flash's memory answers itself, but not while an operation has it
    /// closed.
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.is_flash(addr, cx) {
            return self.defer(cx);
        }
        self.address_check(addr)?;
        if let Some(word) = self.otp_word(addr, size) {
            return if self.busy { self.defer(cx) } else { Ok(word) };
        }
        if let Some(bytes) = self.option_bytes(addr, size) {
            return if self.busy { self.defer(cx) } else { bytes };
        }
        let offset = addr - self.base;
        let value = match offset & !3 {
            reg::ACR => self.acr,
            // The key registers are write-only. Their reset value is 0.
            reg::KEYR | reg::OPTKEYR => 0,
            reg::SR => self.sr | if self.busy { BSY } else { 0 },
            // Sections 3.8.5 and 3.8.6: "no wait state when no flash memory
            // operation is ongoing".
            reg::CR | reg::OPTCR if self.busy => return self.defer(cx),
            reg::CR => self.cr,
            reg::OPTCR => self.optcr,
            _ => return Err(self.names.no_model(offset)),
        };
        let (mask, shift) = lanes(offset, size);
        Ok((value & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.is_flash(addr, cx) || Regs::in_otp(addr).is_some() {
            return self.flash_write(addr, size, value, cx);
        }
        self.address_check(addr)?;
        if (OPTION_BYTES..OPTION_BYTES + 16).contains(&addr) {
            return refused("a write to the option bytes other than through FLASH_OPTCR");
        }
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        let written = value << shift & mask;
        match offset & !3 {
            reg::ACR => self.acr_write(self.acr & !mask | written, cx),
            reg::KEYR => self.key_write(value),
            reg::SR if written & !SR_BITS != 0 => refused("setting a reserved bit of FLASH_SR"),
            reg::SR => {
                self.sr &= !written;
                Ok(())
            }
            // Section 3.5.1: a write "with the BSY bit set causes the AHB bus
            // to stall until the BSY bit is cleared".
            // Section 3.8.6 has wait states for FLASH_OPTCR too.
            reg::CR | reg::OPTCR if self.busy => self.defer(cx).map(|_| ()),
            reg::CR => self.cr_write(self.cr & !mask | written, cx),
            reg::OPTKEYR => self.option_key_write(value),
            reg::OPTCR => self.optcr_write(self.optcr & !mask | written, cx),
            _ => Err(self.names.no_model(offset)),
        }
    }
}

impl Registers for Regs {
    /// Sections 3.5.5 and 3.8.5.
    fn interrupts(&self, cycle: u64) -> u64 {
        let requests = |flag, enable| self.sr & flag != 0 && self.cr & enable != 0;
        let requested = requests(EOP, EOPIE) || requests(OPERR, ERRIE);
        if requested && self.raised_at < cycle { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.busy {
            return refused("a low-power mode while FLASH_SR's BSY is set");
        }
        Ok(false)
    }

    /// The registers go back to their reset values, and the OTP area and the
    /// option bytes stay, which are loaded: section 3.8.6, "at reset release".
    /// The flash latency is the clock tree's, which the chip puts back itself.
    fn reset(&mut self, initial: &Self, _: Reset, cx: &mut BusCx) {
        let options = self.options;
        let kept = Regs { otp: self.otp, options, loaded: options, ..initial.clone() };
        *self = Regs { optcr: options & OPTIONS | OPTLOCK, interrupted: self.busy, ..kept };
        cx.memory(MemoryRequest::WaitStates { addr: self.flash.0, control: self.acr });
        let shared = cx.shared_mut::<Shared>();
        // The chip has put back those it was built with.
        shared.options_load(self.options_for_others(shared.loaded));
    }
}

#[cfg(test)]
mod tests;
