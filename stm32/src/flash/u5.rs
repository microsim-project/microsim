//! The flash memory interface of the STM32U5: RM0456 rev 7 chapter 7, with
//! TrustZone off.
//!
//! An async peripheral, as that of the C0 and G0 in [`crate::flash`]: the
//! registers are [`Regs`], which take the writes to the flash too, and the
//! function runs each operation. It has the bank that the operation changes
//! closed meanwhile, so an access of the core to that bank waits until the
//! operation is over, and the core reads the other bank as before (section
//! 7.3.10).
//!
//! # Reading
//!
//! FLASH_ACR's LATENCY sets the wait states of a flash read, and its LPM the
//! low-power reads, which take longer. Both limit HCLK by the voltage range
//! (tables 54 and 55): see [`crate::clocks::FlashLimits::U5`]. The check works
//! both ways: RCC refuses to raise HCLK beyond what they allow, and FLASH
//! refuses to lower LATENCY or to set LPM below what HCLK needs. What wait
//! states cost in time is not modelled, nor what the prefetch saves.
//!
//! PRFTEN is kept. It "must be set only if at least one wait state is needed"
//! (section 7.3.3), but ST's HAL sets it as firmware starts, at 4 MHz without a
//! wait state. So the model takes it at any LATENCY.
// TODO: measure on hardware what a wait state costs with and without the
// prefetch and the ICACHE, and model it. RM0456 says that a new LATENCY or LPM
// is to be read back, but not how long that takes. The model makes it at once.
//!
//! # Programming and erasing
//!
//! The two keys in FLASH_NSKEYR unlock FLASH_NSCR (section 7.3.5), and LOCK
//! locks it again. A write to it while it is locked does nothing.
//!
//! With PG set the core programs a quad-word, with writes of its four words
//! from the first on, or with BWR set too, a burst of eight quad-words (section
//! 7.3.7). The first word sets WDW, and the last clears it and sets BSY. STRT
//! erases page PNB of bank BKER with PER set, or bank 1 with MER1, bank 2 with
//! MER2, or both (section 7.3.6). Each takes the chip's tprog, tERASE or tME
//! (DS14216 rev 5 table 88). Then EOP is set if EOPIE is, and STRT clears.
//!
//! An operation that the chip refuses sets an error flag at once, and OPERR if
//! ERRIE is set, and nothing changes in the flash (section 7.3.9):
//!
//! - PGSERR: a write to the flash without PG, PG with PER, MER1 or MER2, PER
//!   with MER1 or MER2, STRT with none of the three or while WDW is set, or an
//!   error flag of before that is still set
//! - SIZERR: a write of a byte or a half-word
//! - PGAERR: a first word not aligned to the quad-word or the burst, or a next
//!   word that is not of the same quad-word, or not the next of the burst
//! - PROGERR: a quad-word that is not erased, unless the new one is 0
//!
//! An error empties the write buffer and clears WDW, but for STRT while WDW is
//! set, which leaves it waiting for its next word (ES0587 rev 6 section 2.2.4).
//!
//! The model never sets WRPERR or OPTWERR: the options must be as shipped,
//! with no write protection and no readout protection. FLASH_OPSR reads 0, as
//! no reset has interrupted an operation.
// TODO: measure on hardware when PROGERR rises: the model has it at the last
// word.
//!
//! # Not modelled
//!
//! A fault:
//!
//! - a wrong key, which is a bus error, and a key while FLASH_NSCR is unlocked
//! - the words of a quad-word out of order, which section 7.3.7 does not
//!   describe, and a change of BWR while WDW is set
//! - a burst whose first quad-word is erased and a later one is not, as the
//!   manual does not say what is programmed of it
//! - a page beyond the bank in PNB
//! - the option bytes (FLASH_OPTKEYR, OPTSTRT, OBL_LAUNCH), the OTP area, the
//!   power-down modes of the banks (PDREQ1, PDREQ2, SLEEP_PD), the ECC and the
//!   protection of the flash, and reserved bits
//! - a write to the flash by a debugger or a DMA, or with the flash interface's
//!   clock off in RCC
//! - a reset during an operation, after which the contents "are not guaranteed"
//!   (section 7.3.12)
//! - a low-power mode while BSY is set
//!
//! HSI16, which the chip turns on while PG or STRT is set (sections 7.3.6 and
//! 7.3.7), is not modelled: RCC does not show it running. The ICACHE does not
//! hold anything, so firmware that runs code it has erased reads what is in the
//! flash.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Deferred, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, MemoryRequest, Reset, Size};
use microsim_core::sim::{Time, first};

use super::KEYS;
use crate::clocks::FlashLimits;
use crate::gate::Gate;
use crate::rcc::lanes;
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared};

pub mod reg {
    pub const ACR: u32 = 0x00;
    pub const NSKEYR: u32 = 0x08;
    pub const OPTKEYR: u32 = 0x10;
    pub const NSSR: u32 = 0x20;
    pub const NSCR: u32 = 0x28;
    pub const OPSR: u32 = 0x34;
}

// FLASH_ACR, section 7.9.1.
pub const LATENCY: u32 = 0b1111;
pub const PRFTEN: u32 = 1 << 8;
pub const LPM: u32 = 1 << 11;
pub const PDREQ1: u32 = 1 << 12;
pub const PDREQ2: u32 = 1 << 13;
pub const SLEEP_PD: u32 = 1 << 14;

// FLASH_NSSR, section 7.9.7.
pub const EOP: u32 = 1 << 0;
pub const OPERR: u32 = 1 << 1;
pub const PROGERR: u32 = 1 << 3;
pub const WRPERR: u32 = 1 << 4;
pub const PGAERR: u32 = 1 << 5;
pub const SIZERR: u32 = 1 << 6;
pub const PGSERR: u32 = 1 << 7;
pub const OPTWERR: u32 = 1 << 13;
pub const BSY: u32 = 1 << 16;
pub const WDW: u32 = 1 << 17;
/// The programming errors, of which one that is still set gives PGSERR.
const ERRORS: u32 = PROGERR | WRPERR | PGAERR | SIZERR | PGSERR | OPTWERR;
/// The flags that writing 1 clears.
const CLEARED: u32 = EOP | OPERR | ERRORS;
/// The flags that only the hardware changes: BSY, WDW, OEM1LOCK, OEM2LOCK, PD1
/// and PD2.
const READ_ONLY: u32 = 0x3F << 16;

// FLASH_NSCR, section 7.9.9.
pub const PG: u32 = 1 << 0;
pub const PER: u32 = 1 << 1;
pub const MER1: u32 = 1 << 2;
pub const PNB: u32 = 0xFF << 3;
pub const BKER: u32 = 1 << 11;
pub const BWR: u32 = 1 << 14;
pub const MER2: u32 = 1 << 15;
pub const STRT: u32 = 1 << 16;
const OPTSTRT: u32 = 1 << 17;
pub const EOPIE: u32 = 1 << 24;
pub const ERRIE: u32 = 1 << 25;
const OBL_LAUNCH: u32 = 1 << 27;
const OPTLOCK: u32 = 1 << 30;
pub const LOCK: u32 = 1 << 31;
/// The bits that select an erase.
const ERASES: u32 = PER | MER1 | MER2;
/// The bits that the model has.
const CR_BITS: u32 = PG | ERASES | PNB | BKER | BWR | STRT | EOPIE | ERRIE | OPTLOCK | LOCK;
/// The bits that can only be set, but by the hardware.
const SET_ONLY: u32 = LOCK | OPTLOCK;
const CR_RESET: u32 = LOCK | OPTLOCK;

/// A page of the flash, section 7.3.1.
const PAGE: u32 = 0x2000;
/// The bytes of a quad-word.
const QUAD: u32 = 16;
/// The bytes of a burst.
const BURST: u32 = 8 * QUAD;

/// The registers that the model implements.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ACR", offset: reg::ACR, reset: Some(0) },
    ModelledRegister { name: "NSKEYR", offset: reg::NSKEYR, reset: Some(0) },
    ModelledRegister { name: "NSSR", offset: reg::NSSR, reset: None },
    ModelledRegister { name: "NSCR", offset: reg::NSCR, reset: Some(CR_RESET) },
    ModelledRegister { name: "OPSR", offset: reg::OPSR, reset: None },
];

/// Add FLASH.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let mut named = description.interrupts.iter().zip(&description.interrupt_names);
    let (&irq, _) = named.find(|(_, name)| *name == "global").expect("FLASH has an interrupt");
    let regs = Regs {
        base: description.base,
        names: Names::new(description),
        gate: cx.gate(&description.name),
        irq,
        flash: chip.flash,
        times: Times {
            quad: cx.time("tprog"),
            burst_quad: cx.time("tprog(burst)"),
            page: cx.time("tERASE"),
            bank: cx.time("tME(bank)"),
            all: cx.time("tME"),
        },
        acr: 0,
        cr: CR_RESET,
        sr: 0,
        raised_at: 0,
        first_key: false,
        buffer: None,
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
    cx.builder.programs_in_banks(id, "flash", 2);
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
            waiting_answer(&cx).await;
            continue;
        }
        // A flag requests the interrupt from the cycle after it rose.
        let request = cx.regs(|regs| regs.raised_at + 1);
        let request = (request > cx.now()).then(|| cx.until(request));
        first(std::iter::once(cx.written()).chain(request)).await;
    }
}

/// Run `operation`, with the banks it changes closed.
async fn run(cx: &Cx<Regs>, operation: Operation) {
    if let Operation::Program { addr, words } = &operation {
        for (index, quad) in words.chunks(4).enumerate() {
            let mut erased = true;
            for word in 0..4 {
                let addr = addr + QUAD * index as u32 + 4 * word;
                let old = cx.bus_read(addr, Size::Word).await.expect("the flash is open");
                erased &= old == u32::MAX;
            }
            // Section 7.9.7: PROGERR is set when a quad-word "contains a value
            // different from all 1 before programming, except if the data to
            // write is all 0".
            if erased || quad.iter().all(|&word| word == 0) {
                continue;
            }
            if index > 0 {
                cx.fault(PeripheralFault::Undefined {
                    what: "a burst to the flash whose first quad-word is erased and a later one \
                           is not",
                });
            }
            cx.access(|regs, bus| {
                regs.busy = false;
                regs.fail(PROGERR, bus);
            });
            return;
        }
    }
    let end = cx.access(|regs, bus| {
        let (start, size) = regs.flash;
        for bank in [start, start + size / 2] {
            if regs.changes(&operation, bank) {
                bus.memory(MemoryRequest::Close(bank));
            }
        }
        bus.clock.time_of_edge(bus.cycle) + regs.duration(&operation)
    });
    loop {
        let cycle = cx.nets(|_, clock| clock.edge_at_or_after(end));
        if cx.now() >= cycle {
            break;
        }
        first([cx.until(cycle), cx.clock_changed()]).await;
    }
    cx.access(|regs, bus| regs.finish(operation, bus));
}

/// Answer the access that waited for the end of an operation, if one did.
async fn waiting_answer(cx: &Cx<Regs>) {
    if !cx.regs(|regs| std::mem::take(&mut regs.waiting)) {
        return;
    }
    let access = cx.deferred().await;
    let reads = access.write.is_none();
    let answer = if reads && cx.regs(|regs| regs.is_flash(access.addr)) {
        Ok(cx.bus_read(access.addr, access.size).await.expect("the flash is open"))
    } else {
        cx.access(|regs, bus| regs.perform(&access, bus))
    };
    cx.answer(access, answer);
}

/// What the flash does while BSY is set.
#[derive(Clone, Debug)]
enum Operation {
    /// Program `words`, a quad-word or a burst, from `addr`.
    Program { addr: u32, words: Vec<u32> },
    /// Erase the page at `first`.
    Page { first: u32 },
    /// Erase the bank at `first`.
    Bank { first: u32 },
    /// Erase both banks.
    All,
}

/// How long the operations take: DS14216 rev 5 table 88.
#[derive(Clone)]
struct Times {
    /// Programming a quad-word.
    quad: Time,
    /// Programming a quad-word of a burst.
    burst_quad: Time,
    page: Time,
    bank: Time,
    all: Time,
}

/// The words that were written of a quad-word or a burst.
#[derive(Clone)]
struct Buffer {
    addr: u32,
    words: Vec<u32>,
    burst: bool,
}

/// The registers of FLASH.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    /// Where the flash is, and its size.
    flash: (u32, u32),
    times: Times,
    acr: u32,
    cr: u32,
    /// FLASH_NSSR without BSY and WDW.
    sr: u32,
    /// The cycle at which a flag of FLASH_NSSR last rose.
    raised_at: u64,
    /// The first key of the two was written.
    first_key: bool,
    /// The write buffer, if it holds anything.
    buffer: Option<Buffer>,
    /// The operation that was started, until the function takes it.
    operation: Option<Operation>,
    busy: bool,
    /// An access was deferred until the operation is over.
    waiting: bool,
    /// A reset came during an operation.
    interrupted: bool,
}

fn unmodelled<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Unmodelled { what })
}

fn undefined<T>(what: &'static str) -> Result<T, PeripheralFault> {
    Err(PeripheralFault::Undefined { what })
}

impl Regs {
    fn is_flash(&self, addr: u32) -> bool {
        let (start, size) = self.flash;
        (start..start + size).contains(&addr)
    }

    fn gate_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return unmodelled("the flash interface with its clock disabled in RCC");
        }
        Ok(())
    }

    /// FLASH_NSSR as it reads.
    fn sr(&self) -> u32 {
        let busy = if self.busy { BSY } else { 0 };
        let waits = if self.buffer.is_some() { WDW } else { 0 };
        self.sr | busy | waits
    }

    // ---- operations ----

    /// Whether `operation` changes the bank at `bank`.
    fn changes(&self, operation: &Operation, bank: u32) -> bool {
        match *operation {
            Operation::Program { addr: at, .. }
            | Operation::Page { first: at }
            | Operation::Bank { first: at } => (bank..bank + self.flash.1 / 2).contains(&at),
            Operation::All => true,
        }
    }

    fn duration(&self, operation: &Operation) -> Time {
        match operation {
            Operation::Program { words, .. } if words.len() > 4 => (1..words.len() / 4)
                .fold(self.times.burst_quad, |time, _| time + self.times.burst_quad),
            Operation::Program { .. } => self.times.quad,
            Operation::Page { .. } => self.times.page,
            Operation::Bank { .. } => self.times.bank,
            Operation::All => self.times.all,
        }
    }

    fn start(&mut self, operation: Operation) {
        self.operation = Some(operation);
        self.busy = true;
    }

    /// An operation is over: change the memory, and open the banks again.
    fn finish(&mut self, operation: Operation, cx: &mut BusCx) {
        let (start, size) = self.flash;
        let bank = size / 2;
        match operation {
            Operation::Program { addr, words } => {
                let data = words.iter().flat_map(|word| word.to_le_bytes()).collect();
                cx.memory(MemoryRequest::Program { addr, data });
            }
            Operation::Page { first } => cx.memory(MemoryRequest::Erase { addr: first, len: PAGE }),
            Operation::Bank { first } => cx.memory(MemoryRequest::Erase { addr: first, len: bank }),
            Operation::All => cx.memory(MemoryRequest::Erase { addr: start, len: size }),
        }
        cx.memory(MemoryRequest::Open(start));
        cx.memory(MemoryRequest::Open(start + bank));
        self.busy = false;
        // Section 7.9.9: STRT "is cleared when BSY is cleared in FLASH_NSSR".
        self.cr &= !STRT;
        // Section 7.9.7: EOP "is set only if the nonsecure end of operation
        // interrupts are enabled".
        if self.cr & EOPIE != 0 {
            self.raise(EOP, cx);
        }
    }

    fn raise(&mut self, flags: u32, cx: &BusCx) {
        self.sr |= flags;
        self.raised_at = cx.cycle;
    }

    /// An operation does not run, for the reason that `flag` gives.
    fn error_raise(&mut self, flag: u32, cx: &BusCx) {
        // Section 7.9.7: OPERR "is set only if nonsecure error interrupts are
        // enabled".
        let error = if self.cr & ERRIE != 0 { OPERR } else { 0 };
        self.raise(flag | error, cx);
    }

    /// Programming does not run, for the reason that `flag` gives. "Any
    /// programming error flushes the write buffer" (section 7.3.9).
    fn fail(&mut self, flag: u32, cx: &BusCx) {
        self.error_raise(flag, cx);
        self.buffer = None;
    }

    /// Whether an error of before, or the bits set in FLASH_NSCR `cr`, keep an
    /// operation from starting (section 7.3.9).
    fn is_out_of_sequence(&self, cr: u32) -> bool {
        let programs = cr & PG != 0 && cr & ERASES != 0;
        let mixed = cr & PER != 0 && cr & (MER1 | MER2) != 0;
        self.sr & ERRORS != 0 || programs || mixed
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
            return unmodelled("a write to the flash by a debugger or a DMA");
        }
        self.gate_check(cx)?;
        if self.busy {
            // Section 7.3.10: "the user software must ensure to not stall C-Bus
            // with multiple consecutive writes".
            return self.defer(cx).map(|_| ());
        }
        if self.cr & PG == 0 || self.is_out_of_sequence(self.cr) {
            self.fail(PGSERR, cx);
        } else if size != Size::Word {
            self.fail(SIZERR, cx);
        } else if !self.word_take(addr, value)? {
            self.fail(PGAERR, cx);
        }
        Ok(())
    }

    /// Take a word into the write buffer, and start programming once that is
    /// full. False if the word is not where the next has to be (section 7.3.7).
    fn word_take(&mut self, addr: u32, value: u32) -> Result<bool, PeripheralFault> {
        let burst = self.cr & BWR != 0;
        let bytes = if burst { BURST } else { QUAD };
        let mut buffer = match self.buffer.take() {
            None if !addr.is_multiple_of(bytes) => return Ok(false),
            None => Buffer { addr, words: Vec::new(), burst },
            Some(buffer) if buffer.burst != burst => {
                return undefined("a change of FLASH_NSCR's BWR while FLASH_NSSR's WDW is set");
            }
            Some(buffer) => buffer,
        };
        if addr != buffer.addr + 4 * buffer.words.len() as u32 {
            if !burst && addr & !(QUAD - 1) == buffer.addr {
                return undefined("the words of a quad-word written to the flash out of order");
            }
            return Ok(false);
        }
        buffer.words.push(value);
        if 4 * buffer.words.len() as u32 == bytes {
            self.start(Operation::Program { addr: buffer.addr, words: buffer.words });
        } else {
            self.buffer = Some(buffer);
        }
        Ok(true)
    }

    /// STRT is set with FLASH_NSCR `cr`: start the erase that it selects.
    fn erase(&mut self, cr: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.is_out_of_sequence(cr) || cr & ERASES == 0 || self.buffer.is_some() {
            self.error_raise(PGSERR, cx);
            return Ok(());
        }
        let (start, bank) = (self.flash.0, self.flash.1 / 2);
        let operation = match cr & ERASES {
            PER => {
                let offset = ((cr & PNB) >> 3) * PAGE;
                if offset >= bank {
                    return unmodelled("a page beyond the bank in FLASH_NSCR's PNB");
                }
                let first = if cr & BKER != 0 { start + bank } else { start };
                Operation::Page { first: first + offset }
            }
            MER1 => Operation::Bank { first: start },
            MER2 => Operation::Bank { first: start + bank },
            _ => Operation::All,
        };
        self.start(operation);
        self.cr |= STRT;
        Ok(())
    }

    // ---- registers ----

    /// Take a new FLASH_ACR.
    fn acr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & (PDREQ1 | PDREQ2 | SLEEP_PD) != 0 {
            return unmodelled("a power-down mode of the flash (FLASH_ACR PDREQ or SLEEP_PD)");
        }
        if value & !(LATENCY | PRFTEN | LPM) != 0 {
            return unmodelled("a reserved bit of FLASH_ACR");
        }
        let limits = if value & LPM != 0 { FlashLimits::U5_LOW_POWER } else { FlashLimits::U5 };
        let now = cx.clock.time_of_edge(cx.cycle);
        let clocks = &mut cx.shared_mut::<Shared>().clocks;
        clocks.settle(now)?;
        clocks.flash_reads_set(limits, value & LATENCY)?;
        self.acr = value;
        Ok(())
    }

    /// Take a key for FLASH_NSCR, section 7.3.5.
    fn key_write(&mut self, size: Size, value: u32) -> Result<(), PeripheralFault> {
        if size != Size::Word {
            return unmodelled("a write to FLASH_NSKEYR that is not a word");
        }
        if self.cr & LOCK == 0 {
            return unmodelled("a key in FLASH_NSKEYR while FLASH_NSCR is not locked");
        }
        let second = std::mem::replace(&mut self.first_key, true);
        if value != KEYS[usize::from(second)] {
            // "In the case of a wrong key sequence, a bus error is detected and
            // a HardFault interrupt is generated."
            return unmodelled("a wrong key in FLASH_NSKEYR, which is a bus error,");
        }
        if second {
            self.first_key = false;
            self.cr &= !LOCK;
        }
        Ok(())
    }

    /// Write FLASH_NSCR, section 7.9.9. A write while it is locked does
    /// nothing.
    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.cr & LOCK != 0 {
            return Ok(());
        }
        if value & (OPTSTRT | OBL_LAUNCH) != 0 {
            return unmodelled("the option bytes (FLASH_NSCR OPTSTRT, OBL_LAUNCH)");
        }
        if value & !CR_BITS != 0 {
            return unmodelled("a reserved bit of FLASH_NSCR");
        }
        self.cr = value & !STRT | self.cr & SET_ONLY;
        if value & STRT != 0 { self.erase(self.cr, cx) } else { Ok(()) }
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

/// The registers take bytes, half-words and words, but FLASH_NSKEYR words only.
impl MemoryMapped for Regs {
    /// The flash's memory answers itself, but not from a bank that an operation
    /// has closed.
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.is_flash(addr) {
            return self.defer(cx);
        }
        self.gate_check(cx)?;
        let offset = addr - self.base;
        let value = match offset & !3 {
            reg::ACR => self.acr,
            // The key register is write-only. Its reset value is 0. No reset
            // has interrupted an operation, or the run would have stopped.
            reg::NSKEYR | reg::OPSR => 0,
            reg::NSSR => self.sr(),
            // Section 7.9.9: "no wait state when no flash memory operation is
            // ongoing".
            reg::NSCR if self.busy => return self.defer(cx),
            reg::NSCR => self.cr,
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
        if self.is_flash(addr) {
            return self.flash_write(addr, size, value, cx);
        }
        self.gate_check(cx)?;
        let offset = addr - self.base;
        let (mask, shift) = lanes(offset, size);
        let written = value << shift & mask;
        match offset & !3 {
            reg::ACR => self.acr_write(self.acr & !mask | written, cx),
            reg::NSKEYR => self.key_write(size, value),
            reg::NSSR if written & !(CLEARED | READ_ONLY) != 0 => {
                unmodelled("a reserved bit of FLASH_NSSR")
            }
            reg::NSSR => {
                self.sr &= !written;
                Ok(())
            }
            // Section 7.9.9: "the write access is stalled until BSY bits are
            // reset".
            reg::NSCR if self.busy => self.defer(cx).map(|_| ()),
            reg::NSCR => self.cr_write(self.cr & !mask | written, cx),
            reg::OPTKEYR => unmodelled("the option bytes (FLASH_OPTKEYR)"),
            reg::OPSR => unmodelled("a write to FLASH_OPSR, which is read-only"),
            _ => Err(self.names.no_model(offset)),
        }
    }
}

impl Registers for Regs {
    /// Section 7.8, table 78.
    fn interrupts(&self, cycle: u64) -> u64 {
        let requests = |flag, enable| self.sr & flag != 0 && self.cr & enable != 0;
        let requested = requests(EOP, EOPIE) || requests(OPERR, ERRIE);
        if requested && self.raised_at < cycle { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if mode.is_some() && self.busy {
            return unmodelled("a low-power mode while FLASH_NSSR's BSY is set");
        }
        Ok(false)
    }

    /// The registers go back to their reset values. What FLASH_ACR sets in the
    /// clock tree, the chip puts back itself.
    fn reset(&mut self, initial: &Self, _: Reset, _: &mut BusCx) {
        *self = Regs { interrupted: self.busy, ..initial.clone() };
    }
}

#[cfg(test)]
mod tests;
