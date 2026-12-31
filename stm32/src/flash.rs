//! The flash memory interface of the STM32C0 and G0: RM0490 rev 6 section 4
//! and RM0444 rev 6 chapter 3. The sections cited are RM0490's, whose
//! registers RM0444 lays out alike, but for the second bank's bits.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], which take the writes to the flash too, and the function runs
//! each operation. It has the flash closed meanwhile: an access of the core
//! waits until the operation is over, as "any attempt to read the flash memory
//! stalls the bus" (section 4.3.4).
//!
//! # Reading
//!
//! FLASH_ACR's LATENCY sets the wait states a flash read takes, which limit
//! HCLK in the voltage range (see [`crate::clocks::FlashLimits`]): running HCLK
//! faster than they allow is a fault, as flash reads would fail on the chip.
//! The check works both ways: RCC refuses to raise HCLK beyond what LATENCY
//! allows, and FLASH refuses to lower LATENCY below what HCLK needs.
//!
//! What wait states cost in time is not modelled: instructions take the
//! cycles they take with none. On the chip, flash is read 64 bits at a
//! time, with a prefetch buffer (PRFTEN) and a two-line instruction cache
//! (ICEN, on after reset) in front of it; a hit costs nothing and a miss
//! "at least" the number of wait states (section 4.3.3). So with
//! one wait state, code from flash runs at most as fast as the model says,
//! and code with many branches slower.
// TODO: measure on hardware what a wait state costs with and without the
// prefetch buffer and the cache, and model it.
//!
//! # Programming and erasing
//!
//! The two keys in FLASH_KEYR unlock FLASH_CR (section 4.3.4), and LOCK locks
//! it again. A write to it while it is locked does nothing.
//!
//! With PG set the core programs a double word, with a write of a word to an
//! address aligned to 8 bytes and one to the word after it (section 4.3.6). The
//! first sets CFGBSY, and the second starts the programming, with BSY1 set too.
//! STRT erases page PNB with PER set, or all of the main flash with MER1
//! (section 4.3.5), with CFGBSY and BSY1 set. Each takes the chip's tprog,
//! tERASE or tME (DS13867 rev 4 table 43, DS12232 rev 5 table 44). Then EOP is
//! set if EOPIE is, and STRT clears.
//!
//! An operation that the chip refuses sets an error flag at once, and OPERR if
//! ERRIE is set, and nothing changes in the flash (section 4.3.6, "Programming
//! errors"):
//!
//! - PGSERR: a write to the flash without PG, PG with PER or MER1, PER with
//!   MER1, or an error flag of before that is still set
//! - SIZERR: a write of a byte or a half-word
//! - PGAERR: a first word not aligned to 8 bytes, or a second word that is not
//!   the first's neighbour
//! - PROGERR: a double word that is not erased, unless the new one is 0
//!
//! The model never sets WRPERR or RDERR: the options must be as shipped, with
//! no write protection, PCROP or read protection.
// TODO: measure on hardware whether CFGBSY stays set after an error in the first
// word of a double word. The model clears it, so that the next write starts a
// new double word. And when PROGERR rises: the model has it at the second word.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - a wrong key, which is a bus error, and a key while FLASH_CR is unlocked
//! - a write to FLASH_CR while CFGBSY is set, which "causes HardFault"
//! - STRT with neither PER nor MER1 set
//! - a page beyond the main flash in PNB, which section 4.7.5 does not allow
//! - fast programming (FSTPG), the OTP area, the option bytes (FLASH_OPTKEYR,
//!   OPTSTRT, OBL_LAUNCH), the securable area (SEC_PROT), the second bank's
//!   bits of the STM32G0, and FLASH_ECCR
//! - a write to the flash while BSY1 is set, through its addresses from 0, by a
//!   debugger or by a DMA, or with the flash interface's clock off in RCC
//! - a reset during an operation, after which success "is not guaranteed"
//!   (section 4.3.4)
//! - a low-power mode while BSY1 is set
//!
//! The flash's clock, the HSI48 by 3 on the C0 and HSI16 on the G0, which the
//! chip turns on for an operation (section 4.3.5), is not modelled: RCC does
//! not show it running. The cache does not hold anything, so firmware that
//! runs code it has erased reads what is in the flash.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Deferred, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Size};
use microsim_core::sim::{Time, first};

use crate::gate::Gate;
use crate::rcc::lanes;
use crate::{
    BootMemory, Context, Description, ModelledRegister, Names, PeripheralDescription, Shared,
};

pub mod reg {
    pub const ACR: u32 = 0x00;
    pub const KEYR: u32 = 0x08;
    pub const OPTKEYR: u32 = 0x0C;
    pub const SR: u32 = 0x10;
    pub const CR: u32 = 0x14;
}

// FLASH_ACR, section 4.7.1.
/// FLASH_ACR after reset: DBG_SWEN, ICEN, and bit 10, which is reserved. EMPTY
/// reads 0: the main flash holds firmware.
const ACR_RESET: u32 = 0x0004_0600;
const LATENCY: u32 = 0b111;
const ICEN: u32 = 1 << 9;
const ICRST: u32 = 1 << 11;
/// LATENCY, PRFTEN, ICEN, ICRST, EMPTY and DBG_SWEN. The other bits are
/// reserved, "must be kept at reset value".
const ACR_FIELDS: u32 = LATENCY | 1 << 8 | ICEN | ICRST | 1 << 16 | 1 << 18;

/// Section 4.7.2.
pub const KEYS: [u32; 2] = [0x4567_0123, 0xCDEF_89AB];
/// The keys of FLASH_OPTKEYR on the STM32F4 and the STM32U5: RM0383 rev 4
/// section 3.8.3 and RM0456 rev 7 section 7.9.4.
pub const OPTION_KEYS: [u32; 2] = [0x0819_2A3B, 0x4C5D_6E7F];

// FLASH_SR, section 4.7.4.
pub const EOP: u32 = 1 << 0;
pub const OPERR: u32 = 1 << 1;
pub const PROGERR: u32 = 1 << 3;
pub const WRPERR: u32 = 1 << 4;
pub const PGAERR: u32 = 1 << 5;
pub const SIZERR: u32 = 1 << 6;
pub const PGSERR: u32 = 1 << 7;
pub const MISSERR: u32 = 1 << 8;
pub const FASTERR: u32 = 1 << 9;
pub const RDERR: u32 = 1 << 14;
pub const OPTVERR: u32 = 1 << 15;
pub const BSY1: u32 = 1 << 16;
pub const CFGBSY: u32 = 1 << 18;
/// The programming errors, of which one that is still set gives PGSERR.
const ERRORS: u32 = PROGERR | WRPERR | PGAERR | SIZERR | PGSERR | MISSERR | FASTERR;
/// The flags that writing 1 clears.
const CLEARED: u32 = EOP | OPERR | ERRORS | RDERR | OPTVERR;

// FLASH_CR, section 4.7.5.
pub const PG: u32 = 1 << 0;
pub const PER: u32 = 1 << 1;
pub const MER1: u32 = 1 << 2;
pub const PNB: u32 = 0x7F << 3;
pub const STRT: u32 = 1 << 16;
const OPTSTRT: u32 = 1 << 17;
const FSTPG: u32 = 1 << 18;
pub const EOPIE: u32 = 1 << 24;
pub const ERRIE: u32 = 1 << 25;
const RDERRIE: u32 = 1 << 26;
const OBL_LAUNCH: u32 = 1 << 27;
const SEC_PROT: u32 = 1 << 28;
const OPTLOCK: u32 = 1 << 30;
pub const LOCK: u32 = 1 << 31;
/// The bits that the model has.
const CR_BITS: u32 = PG | PER | MER1 | PNB | STRT | EOPIE | ERRIE | RDERRIE | OPTLOCK | LOCK;
/// The bits that can only be set, but by the hardware.
const SET_ONLY: u32 = LOCK | OPTLOCK;
const CR_RESET: u32 = LOCK | OPTLOCK;

/// A page of the main flash, section 4.3.1.
const PAGE: u32 = 2048;

/// The registers that the model implements. The others, for the option bytes,
/// are faults.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ACR", offset: reg::ACR, reset: Some(ACR_RESET) },
    ModelledRegister { name: "KEYR", offset: reg::KEYR, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(CR_RESET) },
];

pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let &[irq] = description.interrupts.as_slice() else { panic!("FLASH has one interrupt") };
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        flash: chip.flash,
        times: Times { program: cx.time("tprog"), page: cx.time("tERASE"), all: cx.time("tME") },
        acr: ACR_RESET,
        cr: CR_RESET,
        sr: 0,
        raised_at: 0,
        first_key: false,
        first_word: None,
        operation: None,
        busy: false,
        waiting: false,
        interrupted: false,
    };
    let last = description.base + description.size - 1;
    let id = cx.builder.peripheral(
        &description.name,
        description.base,
        last,
        Async::new(regs, behaviour),
    );
    cx.builder.programs(id, "flash");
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
async fn run(cx: &Cx<Regs>, operation: Operation) {
    if let Operation::Program { addr, value } = operation {
        let low = cx.bus_read(addr, Size::Word).await.expect("the flash is open");
        let high = cx.bus_read(addr + 4, Size::Word).await.expect("the flash is open");
        // Section 4.7.4: PROGERR is set "when a double-word address to be
        // programmed contains a value different from '0xFFFF FFFF' before
        // programming, except if the data to write is '0x0000 0000'".
        if (low, high) != (u32::MAX, u32::MAX) && value != 0 {
            cx.access(|regs, bus| {
                regs.busy = false;
                regs.fail(PROGERR, bus);
            });
            return;
        }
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

/// What the flash does while BSY1 is set.
#[derive(Clone, Copy, Debug)]
enum Operation {
    /// Program the double word `value` at `addr`.
    Program { addr: u32, value: u64 },
    /// Erase the page at `first`.
    Page { first: u32 },
    /// Erase the main flash.
    All,
}

/// How long the operations take: DS13867 rev 4 table 43, DS12232 rev 5 table
/// 44.
#[derive(Clone)]
struct Times {
    program: Time,
    page: Time,
    all: Time,
}

/// The registers of FLASH.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    /// Where the main flash is, and its size.
    flash: (u32, u32),
    times: Times,
    acr: u32,
    cr: u32,
    /// FLASH_SR without BSY1 and CFGBSY.
    sr: u32,
    /// The cycle at which a flag of FLASH_SR last rose.
    raised_at: u64,
    /// The first key of the two was written.
    first_key: bool,
    /// The first word of a double word, and its address.
    first_word: Option<(u32, u32)>,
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

impl Regs {
    /// Whether `addr` is in the main flash, or where it shows at 0.
    fn is_flash(&self, addr: u32, cx: &BusCx) -> bool {
        let (start, size) = self.flash;
        let shows = cx.shared::<Shared>().at_zero == BootMemory::Flash;
        shows && addr < size || (start..start + size).contains(&addr)
    }

    /// The addresses from 0 are this peripheral's, also while the SRAM or the
    /// system memory shows there.
    fn address_check(&self, addr: u32) -> Result<(), PeripheralFault> {
        if addr < self.flash.1 { Err(PeripheralFault::BadDataAddress { addr }) } else { Ok(()) }
    }

    fn gate_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("the flash interface with its clock disabled in RCC");
        }
        Ok(())
    }

    /// FLASH_SR as it reads.
    fn sr(&self) -> u32 {
        let busy = if self.busy { BSY1 | CFGBSY } else { 0 };
        let pending = if self.first_word.is_some() { CFGBSY } else { 0 };
        self.sr | busy | pending
    }

    // ---- operations ----

    fn duration(&self, operation: Operation) -> Time {
        match operation {
            Operation::Program { .. } => self.times.program,
            Operation::Page { .. } => self.times.page,
            Operation::All => self.times.all,
        }
    }

    fn start(&mut self, operation: Operation) {
        self.operation = Some(operation);
        self.busy = true;
    }

    /// An operation is over: change the memory, and open the flash again.
    fn finish(&mut self, operation: Operation, cx: &mut BusCx) {
        let (start, size) = self.flash;
        match operation {
            Operation::Program { addr, value } => {
                let data = value.to_le_bytes().to_vec();
                cx.memory(MemoryRequest::Program { addr, data });
            }
            Operation::Page { first } => cx.memory(MemoryRequest::Erase { addr: first, len: PAGE }),
            Operation::All => cx.memory(MemoryRequest::Erase { addr: start, len: size }),
        }
        cx.memory(MemoryRequest::Open(start));
        self.busy = false;
        // Section 4.7.5: "The hardware clears it when one of BSY1 and BSY2
        // flags in the FLASH_SR register transits to zero."
        self.cr &= !STRT;
        // Section 4.7.4: EOP "is set only if the end of operation interrupts
        // are enabled".
        if self.cr & EOPIE != 0 {
            self.raise(EOP, cx);
        }
    }

    fn raise(&mut self, flags: u32, cx: &BusCx) {
        self.sr |= flags;
        self.raised_at = cx.cycle;
    }

    /// An operation does not run, for the reason that `flag` gives, and a
    /// double word under way is dropped.
    fn fail(&mut self, flag: u32, cx: &BusCx) {
        // Section 4.7.4: OPERR "is set only if error interrupts are enabled".
        let error = if self.cr & ERRIE != 0 { OPERR } else { 0 };
        self.raise(flag | error, cx);
        self.first_word = None;
    }

    /// The error that keeps an operation from starting with FLASH_CR `cr`, if
    /// there is one: an error of before, or a sequence error (section 4.3.6).
    fn sequence_error(&self, cr: u32) -> Option<u32> {
        let programs = cr & PG != 0;
        let erases = cr & (PER | MER1);
        let mixed = (programs && erases != 0) || erases == PER | MER1;
        (self.sr & ERRORS != 0 || mixed).then_some(PGSERR)
    }

    /// The core writes to the flash.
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
        self.gate_check(cx)?;
        if self.busy {
            return refused("a write to the flash while FLASH_SR's BSY1 is set");
        }
        if addr < self.flash.0 {
            return refused("a write to the flash through its addresses from 0");
        }
        let error = if self.cr & PG == 0 {
            // Section 4.7.4: PGSERR is set "when a write access to the flash
            // memory is performed by the code while PG or FSTPG have not been
            // set previously".
            Some(PGSERR)
        } else if let Some(error) = self.sequence_error(self.cr) {
            Some(error)
        } else if size != Size::Word {
            Some(SIZERR)
        } else {
            match self.first_word {
                None if addr & 7 != 0 => Some(PGAERR),
                None => {
                    self.first_word = Some((addr, value));
                    None
                }
                Some((first, _)) if addr != first + 4 => Some(PGAERR),
                Some((first, low)) => {
                    self.first_word = None;
                    let value = u64::from(value) << 32 | u64::from(low);
                    self.start(Operation::Program { addr: first, value });
                    None
                }
            }
        };
        if let Some(flag) = error {
            self.fail(flag, cx);
        }
        Ok(())
    }

    /// STRT is set with FLASH_CR `cr`: start the erase that it selects.
    fn erase(&mut self, cr: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if let Some(flag) = self.sequence_error(cr) {
            self.fail(flag, cx);
            return Ok(());
        }
        let operation = match cr & (PER | MER1) {
            0 => return undefined("FLASH_CR's STRT with neither PER nor MER1 set"),
            PER => {
                let offset = ((cr & PNB) >> 3) * PAGE;
                if offset >= self.flash.1 {
                    return refused("a page beyond the main flash in FLASH_CR's PNB");
                }
                Operation::Page { first: self.flash.0 + offset }
            }
            _ => Operation::All,
        };
        self.start(operation);
        self.cr |= STRT;
        Ok(())
    }

    // ---- registers ----

    fn acr_write(&mut self, new: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if (new ^ ACR_RESET) & !ACR_FIELDS != 0 {
            return refused("changing a reserved bit of FLASH_ACR");
        }
        let latency = new & LATENCY;
        if latency >= cx.shared::<Shared>().clocks.limits().latencies() {
            return refused("a reserved FLASH_ACR LATENCY value");
        }
        if new & ICRST != 0 && new & ICEN != 0 {
            // "This bit can be written only when the instruction cache is
            // disabled."
            return refused(
                "resetting the instruction cache while it is enabled (FLASH_ACR ICRST)",
            );
        }
        // TODO: on hardware, how long until the new LATENCY reads back
        // ("a new write into the bitfield becomes effective when it returns
        // the same value upon read"). The model makes it at once.
        cx.shared_mut::<Shared>().clocks.flash_latency_set(latency)?;
        self.acr = new;
        Ok(())
    }

    /// Take a key for FLASH_CR, section 4.3.4.
    fn key_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if self.cr & LOCK == 0 {
            return refused("a key in FLASH_KEYR while FLASH_CR is not locked");
        }
        let second = std::mem::replace(&mut self.first_key, true);
        if value != KEYS[usize::from(second)] {
            // "In the case of a wrong key sequence, a bus error is detected and
            // a Hard Fault interrupt is generated."
            return refused("a wrong key in FLASH_KEYR, which is a bus error,");
        }
        if second {
            self.first_key = false;
            self.cr &= !LOCK;
        }
        Ok(())
    }

    /// Write FLASH_CR, section 4.7.5. A write while it is locked does nothing.
    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.cr & LOCK != 0 {
            return Ok(());
        }
        if self.sr() & CFGBSY != 0 {
            // Section 4.7.5: "This register must not be modified when CFGBSY
            // [...] is set. This would result in a HardFault exception."
            return refused("a write to FLASH_CR while FLASH_SR's CFGBSY is set, a HardFault,");
        }
        let what = if value & FSTPG != 0 {
            "fast programming of the flash (FLASH_CR FSTPG)"
        } else if value & (OPTSTRT | OBL_LAUNCH) != 0 {
            "the option bytes (FLASH_CR OPTSTRT, OBL_LAUNCH)"
        } else if value & SEC_PROT != 0 {
            "the securable memory area (FLASH_CR SEC_PROT)"
        } else if value & !CR_BITS != 0 {
            "setting a reserved bit of FLASH_CR, or one of a second bank"
        } else {
            let cr = value & !STRT | self.cr & SET_ONLY;
            let start = value & STRT != 0;
            self.cr = cr;
            return if start { self.erase(cr, cx) } else { Ok(()) };
        };
        refused(what)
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

/// The registers take bytes, half-words and words. FLASH_KEYR takes the keys
/// as words.
impl MemoryMapped for Regs {
    /// The flash's memory answers itself, but not while an operation has it
    /// closed.
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.is_flash(addr, cx) {
            return self.defer(cx);
        }
        self.address_check(addr)?;
        self.gate_check(cx)?;
        let offset = addr - self.base;
        let value = match offset & !3 {
            reg::ACR => self.acr,
            // The key register is write-only. Its reset value is 0.
            reg::KEYR => 0,
            reg::SR => self.sr(),
            // Section 4.7.5: "no wait state when no flash memory operation is
            // on going".
            reg::CR if self.busy => return self.defer(cx),
            reg::CR => self.cr,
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
        if self.is_flash(addr, cx) {
            return self.flash_write(addr, size, value, cx);
        }
        self.address_check(addr)?;
        self.gate_check(cx)?;
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        let written = value << shift & mask;
        match offset & !3 {
            reg::ACR => self.acr_write(self.acr & !mask | written, cx),
            reg::KEYR => self.key_write(value),
            reg::SR if written & !(CLEARED | BSY1 | CFGBSY) != 0 => {
                refused("setting a reserved bit of FLASH_SR")
            }
            reg::SR => {
                self.sr &= !written;
                Ok(())
            }
            reg::CR => self.cr_write(self.cr & !mask | written, cx),
            reg::OPTKEYR => refused("the option bytes (FLASH_OPTKEYR)"),
            _ => Err(self.names.no_model(offset)),
        }
    }
}

impl Registers for Regs {
    /// Section 4.6, table 25. RDERR never rises, as PCROP is not modelled.
    fn interrupts(&self, cycle: u64) -> u64 {
        let requests = |flag, enable| self.sr & flag != 0 && self.cr & enable != 0;
        let requested = requests(EOP, EOPIE) || requests(OPERR, ERRIE);
        if requested && self.raised_at < cycle { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.busy {
            return refused("a low-power mode while FLASH_SR's BSY1 is set");
        }
        Ok(false)
    }

    /// The registers go back to their reset values. The flash latency is the
    /// clock tree's, which the chip puts back itself.
    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        *self = Regs { interrupted: self.busy, ..initial.clone() };
    }
}

#[cfg(feature = "stm32f3")]
pub mod f3;
#[cfg(feature = "stm32f4")]
pub mod f4;
#[cfg(feature = "stm32u5")]
pub mod u5;

#[cfg(all(test, feature = "stm32c0", feature = "stm32g0"))]
mod tests;
