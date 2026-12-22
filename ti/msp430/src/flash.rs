//! The flash memory controller, which writes and erases flash and the
//! information memory. SLAU144K chapter 7, SLAS735J "Flash Memory".
//!
//! An async peripheral: the core's writes to flash and the information
//! memory come to its registers (see [`crate::chip`]), and its function
//! times each write or erase, then changes the memory as a bus master
//! does.
//!
//! # Registers
//!
//! FCTL1 to FCTL3 are accessed as words: "Any read or write access must use
//! word instructions", section 7.3.7, so a byte access faults. A write must
//! have FWKEY, 0A5h, in the upper byte. Any other value sets KEYV and
//! causes a PUC, which leaves KEYV set: only a POR resets it, table 7-4. A
//! read has 096h there. Writing 1 to LOCKA toggles it, and writing 0 leaves
//! it, section 7.2.1. The MSP430G2xx has no FCTL4, SLAS735J table 14, and
//! neither has the model.
//!
//! # The timing generator
//!
//! FSSELx selects ACLK, MCLK or SMCLK, which FNx divides by FNx + 1,
//! section 7.3.1. That is fFTG, which must be within 257 to 476 kHz,
//! SLAS735J: an operation started outside that range faults, as section
//! 7.3.1.1 calls its result unpredictable. An operation takes the cycles
//! of fFTG that SLAS735J gives, from the write that starts it: 30 for a
//! byte or word write, 25 for the first write of a block write, 18 for each
//! later one, 6 to end the block, 4819 for a segment erase and 10593 for a
//! mass erase. While it counts ACLK or SMCLK, the basic clock module keeps
//! that clock from changing, see [`crate::bcs`]. A change of MCLK while an
//! operation counts it faults.
// TODO: measure on an MSP430G2553 where the divider's count starts. The model
// starts it at the write that starts the operation.
//!
//! # Writing and erasing
//!
//! WRT selects a byte or word write, BLKWRT with WRT a block write, ERASE
//! a segment erase, MERAS a mass erase of main memory, and MERAS with ERASE
//! one of main memory and, unless LOCKA is set, the information memory,
//! tables 7-1 and 7-2. Any other combination faults when flash is written.
//! A write to flash with none of them set sets ACCVIFG, and the flash is
//! unaffected, section 7.3.4.
//!
//! A write programs bits from 1 to 0 only: the flash then holds what it
//! held and what was written, ANDed, section 7.3.2. Information memory
//! that nothing has written holds what the chip was shipped with, so a
//! write to it faults. An erase starts with a write to an address in the
//! range to be erased: a segment erase erases that address's segment, of
//! 512 bytes in main memory and 64 in the information memory, section 7.2.
//! A write to an address outside the range of a mass erase does nothing,
//! section 7.3.2. Erased flash reads as 0FFh.
//!
//! The memory changes over the first cycles of an operation, as nothing may
//! read it while BUSY is set. At the end BUSY clears, and after an erase
//! ERASE and MERAS do too, section 7.3.2.
//!
//! In a block write, WAIT is clear while each write is programmed, and set
//! when the next may be written, section 7.3.3.4 and figure 7-10. Clearing
//! BLKWRT while WAIT is set ends the block: WAIT is clear for the 6 cycles
//! of the end, and then BUSY clears. So does setting LOCK while WAIT is
//! set, which clears BLKWRT, section 7.4.3. A write outside the block of
//! the first write faults, as SLAU144K has software end the block at its
//! border.
//!
//! # While BUSY
//!
//! An instruction fetched from flash is 3FFFh, which is JMP $, table 7-3.
//! So the core loops in place after a write from flash until the operation
//! ends, and runs on from RAM after one from there. Interrupts are held off
//! on the MSP430G2xx, section 7.3.4, which the chip does: see
//! [`crate::chip`]. Writing FCTL1 or FCTL2 is an access violation, section
//! 7.3.7, which faults, see below, except clearing BLKWRT while WAIT is set.
//!
//! # ACCVIFG
//!
//! With ACCVIE set in IE1, ACCVIFG requests the NMI, section 7.3.8. The
//! SFRs see to that, from what the peripherals share: see [`crate::sfr`].
//!
//! # Faults
//!
//! These are undefined, and fault:
//!
//! - a read of flash while BUSY, which table 7-3 says reads 3FFFh and section
//!   7.3.4 says has an unpredictable result,
//! - a write to flash while BUSY, other than the writes of a block write while
//!   WAIT is set, which section 7.3.4 says makes the operation's result
//!   unpredictable,
//! - an instruction fetched from flash during a block write, for which table
//!   7-3 gives no instruction,
//! - a write to FCTL1 or FCTL2 while BUSY, of which section 7.3.7 does not say
//!   whether it takes effect,
//! - a write or erase while LOCK is set, and of segment A while LOCKA is, which
//!   sections 7.2.1 and 7.4.3 say are locked without saying what such a write
//!   does,
//! - a third write to a word between erasures, which section 7.3.3 says can
//!   damage it,
//! - programming a block of 64 bytes for longer than tCPT, 10 ms, between
//!   erasures, SLAS735J: 27 of the 30 cycles of each byte or word write,
//!   section 7.3.3.1, and the whole of a block write, section 7.3.3.4,
//! - a reset during an operation, after which the result is unpredictable,
//!   section 7.3.4,
//! - setting EMEX, which makes the result unpredictable, section 7.3.5, and
//!   setting FAIL or KEYV, which the controller sets,
//! - setting EEI or EEIEX, which the MSP430G2xx does not have, table 7-5, or a
//!   reserved bit.
//!
//! These are not modelled, and fault: a low-power mode that stops the
//! timing generator's clock during an operation, which section 7.3.1.1 says
//! keeps it on, and a timing generator clock that has no oscillator, which
//! would set FAIL. The writes to each word are counted from power-on, so
//! firmware loaded there counts as none.

use std::collections::BTreeMap;
use std::ops::{Range, RangeInclusive};

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Reset, Size};
use microsim_core::sim::{Time, first};
use microsim_desc::{Chip as Description, Peripheral as PeripheralDescription};

use crate::bcs::{Line, Tick};
use crate::reset;
use crate::sfr::Shared;

/// The bits of FCTL1. SLAU144K table 7-5.
pub mod fctl1 {
    pub const BLKWRT: u8 = 0x80;
    pub const WRT: u8 = 0x40;
    pub const EEIEX: u8 = 0x10;
    pub const EEI: u8 = 0x08;
    pub const MERAS: u8 = 0x04;
    pub const ERASE: u8 = 0x02;
    /// Bits 5 and 0.
    pub const RESERVED: u8 = 0x21;
    /// The bits that select what a write to flash does.
    pub const MODE: u8 = BLKWRT | WRT | MERAS | ERASE;
    /// The mode of a block write.
    pub const BLOCK_WRITE: u8 = BLKWRT | WRT;
    /// The mode that erases main memory and, unless LOCKA is set, the
    /// information memory.
    pub const ALL_ERASE: u8 = MERAS | ERASE;
}

/// The fields of FCTL2. SLAU144K table 7-7.
pub mod fctl2 {
    pub const FSSEL: u8 = 0xC0;
    pub const FN: u8 = 0x3F;
}

/// The bits of FCTL3. SLAU144K table 7-8.
pub mod fctl3 {
    pub const FAIL: u8 = 0x80;
    pub const LOCKA: u8 = 0x40;
    pub const EMEX: u8 = 0x20;
    pub const LOCK: u8 = 0x10;
    pub const WAIT: u8 = 0x08;
    pub const ACCVIFG: u8 = 0x04;
    pub const KEYV: u8 = 0x02;
    pub const BUSY: u8 = 0x01;
}

/// The password that a write has in its upper byte.
pub const FWKEY: u32 = 0xA500;

/// What a read has in its upper byte.
pub const FRKEY: u16 = 0x9600;

/// fFTG's range, in Hz. SLAS735J "Flash Memory".
pub const FTG: RangeInclusive<u64> = 257_000..=476_000;

/// The cycles of fFTG that the operations take, which "are hardwired into
/// the Flash Controller's state machine". SLAS735J "Flash Memory". They are the
/// same on every chip, and so no parameters of it.
pub mod cycles {
    /// tWord, a byte or word write.
    pub const WORD: u64 = 30;
    /// tBlock,0, the first write of a block write.
    pub const BLOCK_FIRST: u64 = 25;
    /// tBlock,1-63, each later write of a block write.
    pub const BLOCK_NEXT: u64 = 18;
    /// tBlock,End, the end of a block write.
    pub const BLOCK_END: u64 = 6;
    /// tSeg Erase.
    pub const SEGMENT_ERASE: u64 = 4819;
    /// tMass Erase.
    pub const MASS_ERASE: u64 = 10593;
    /// Those of a byte or word write that the programming voltage is
    /// applied for. SLAU144K section 7.3.3.1.
    pub const PROGRAMMING: u64 = 27;
}

/// tCPT, the most time a block may be programmed for between erasures.
/// SLAS735J "Flash Memory".
///
/// It is a limit on the firmware, the same for every chip, and so no parameter
/// of it.
pub const TCPT: Time = Time::from_us(10_000);

/// A segment of main memory, in bytes. SLAU144K section 7.2.
const MAIN_SEGMENT: u32 = 512;
/// A segment of the information memory.
const INFO_SEGMENT: u32 = 64;
/// A block, which a block write writes and tCPT is counted for.
const BLOCK: u32 = 64;

/// What the controller counts its clock as, see [`crate::bcs::Clocks`].
const WHO: &str = "the flash controller";

/// What the chip asks of the controller before it lets the core fetch,
/// read or take an interrupt.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Busy {
    /// BUSY is set.
    pub busy: bool,
    /// A block write is in progress.
    pub block: bool,
}

/// The clock that the timing generator divides.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Source {
    Aclk,
    Mclk,
    Smclk,
}

/// What the controller does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    Idle,
    /// A byte or word write, or an erase.
    Busy,
    /// A block write of the block at `block`, whose programming voltage
    /// came on at `since`.
    Block {
        block: u32,
        since: Time,
        phase: Phase,
    },
}

/// Where a block write is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    /// A write is programmed: WAIT is clear.
    Programming,
    /// The next write may come: WAIT is set.
    Ready,
    /// The block ends: WAIT is clear.
    Ending,
}

/// What the memory gets at the end of an operation.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Effect {
    /// The value written, ANDed into what is there.
    Program { addr: u32, size: Size, value: u32 },
    /// Erased to 0FFh.
    Erase(Vec<Range<u32>>),
    /// Nothing: the end of a block write.
    End,
}

/// An operation, which ends at `end`.
#[derive(Clone, Debug, PartialEq, Eq)]
struct Operation {
    end: Time,
    effect: Effect,
}

/// The registers of the flash controller, and what it does.
#[derive(Clone, Debug)]
pub struct Regs {
    /// The addresses of FCTL1, FCTL2 and FCTL3.
    addresses: [u32; 3],
    /// Main memory.
    main: Range<u32>,
    /// The information memory, whose last segment is segment A.
    info: Range<u32>,
    fctl1: u8,
    fctl2: u8,
    /// FCTL3 without BUSY and WAIT, which `state` gives.
    fctl3: u8,
    state: State,
    /// The operation that the function is to time.
    pending: Option<Operation>,
    /// The clock of the operation in progress.
    source: Option<Source>,
    /// The writes to each word since power-on or its erase, by its
    /// address.
    writes: BTreeMap<u32, u8>,
    /// How long each block has been programmed for since power-on or its
    /// erase, by its address.
    programmed: BTreeMap<u32, Time>,
    /// A reset came during an operation.
    aborted: bool,
}

pub type Flash = Async<Regs>;

/// The flash controller `peripheral` of `device`, which writes its flash
/// and information memory.
pub fn new(device: &Description, peripheral: &PeripheralDescription) -> Result<Flash, String> {
    let memory = |name| {
        let memory = device.memories.iter().find(|memory| memory.name == name);
        let range = memory.and_then(|memory| Some(memory.start..memory.start + memory.size?));
        range.ok_or(format!("its flash controller needs the memory {name}, with its size"))
    };
    let register = |name| {
        let register = peripheral.registers.iter().find(|register| register.name == name);
        let register = register.map(|register| (register.address, register.reset.value as u8));
        register.ok_or(format!("{} has no {name}", peripheral.name))
    };
    let [(fctl1, reset1), (fctl2, reset2), (fctl3, reset3)] =
        [register("FCTL1")?, register("FCTL2")?, register("FCTL3")?];
    let regs = Regs {
        addresses: [fctl1, fctl2, fctl3],
        main: memory("flash")?,
        info: memory("info")?,
        fctl1: reset1,
        fctl2: reset2,
        fctl3: reset3 & !(fctl3::BUSY | fctl3::WAIT),
        state: State::Idle,
        pending: None,
        source: None,
        writes: BTreeMap::new(),
        programmed: BTreeMap::new(),
        aborted: false,
    };
    Ok(Async::new(regs, behaviour))
}

/// Time each operation, then change the memory and finish it.
async fn behaviour(cx: Cx<Regs>) {
    if cx.regs(|regs| regs.aborted) {
        cx.fault(PeripheralFault::Undefined {
            what: "a reset during a flash write or erase, whose result SLAU144K section 7.3.4 \
                   calls unpredictable",
        });
        return;
    }
    loop {
        let Some(operation) = cx.regs(|regs| regs.pending.take()) else {
            cx.written().await;
            continue;
        };
        match operation.effect {
            Effect::Erase(ranges) => erase(&cx, &ranges).await,
            Effect::Program { addr, size, value } => {
                let held = cx.bus_read(addr, size).await;
                let held = held.expect("the flash controller reads its own memory");
                let written = cx.bus_write(addr, size, held & value).await;
                written.expect("the flash controller writes its own memory");
            }
            Effect::End => {}
        }
        if let Err(fault) = wait(&cx, operation.end).await {
            cx.fault(fault);
            return;
        }
        if let Err(fault) = cx.access(Regs::finish) {
            cx.fault(fault);
            return;
        }
    }
}

/// The words an erase writes in a cycle, within what a bus master may ask
/// for in one.
const ERASED_PER_CYCLE: usize = 512;

/// Erase `ranges` to 0FFh, a cycle for each [`ERASED_PER_CYCLE`] words.
async fn erase(cx: &Cx<Regs>, ranges: &[Range<u32>]) {
    let words = ranges.iter().flat_map(|range| range.clone().step_by(2)).collect::<Vec<_>>();
    for (n, chunk) in words.chunks(ERASED_PER_CYCLE).enumerate() {
        if n > 0 {
            let next = cx.now() + 1;
            cx.until(next).await;
        }
        for &addr in chunk {
            let written = cx.bus_write(addr, Size::Half, 0xFFFF).await;
            written.expect("the flash controller erases its own memory");
        }
    }
}

/// Wait for the first edge of MCLK at or after `end`.
async fn wait(cx: &Cx<Regs>, end: Time) -> Result<(), PeripheralFault> {
    loop {
        let cycle = cx.nets(|_, clock| clock.edge_at_or_after(end));
        if cx.now() >= cycle {
            return Ok(());
        }
        let (which, ()) = first([cx.until(cycle), cx.clock_changed()]).await;
        if which == 1 && cx.regs(|regs| regs.source) == Some(Source::Mclk) {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of MCLK while the flash timing generator counts it",
            });
        }
    }
}

/// The bytes of an access.
fn bytes(size: Size) -> u32 {
    match size {
        Size::Byte => 1,
        _ => 2,
    }
}

impl Regs {
    /// What the chip asks of the controller.
    pub fn busy(&self) -> Busy {
        Busy { busy: self.state != State::Idle, block: matches!(self.state, State::Block { .. }) }
    }

    /// Segment A, the last of the information memory.
    fn segment_a(&self) -> Range<u32> {
        self.info.end - INFO_SEGMENT..self.info.end
    }

    /// The segment that has `addr`.
    fn segment(&self, addr: u32) -> Range<u32> {
        let size = if self.info.contains(&addr) { INFO_SEGMENT } else { MAIN_SEGMENT };
        let start = addr & !(size - 1);
        start..start + size
    }

    /// Fault if `range` is locked.
    fn unlocked(&self, range: &Range<u32>) -> Result<(), PeripheralFault> {
        if self.fctl3 & fctl3::LOCK != 0 {
            return Err(PeripheralFault::Undefined {
                what: "a flash write or erase with LOCK set, which SLAU144K section 7.4.3 says \
                       locks the flash without saying what such a write does",
            });
        }
        let a = self.segment_a();
        if self.fctl3 & fctl3::LOCKA != 0 && range.start < a.end && a.start < range.end {
            return Err(PeripheralFault::Undefined {
                what: "a write or erase of segment A with LOCKA set, which SLAU144K section \
                       7.2.1 says cannot be done without saying what such a write does",
            });
        }
        Ok(())
    }

    /// Count a write to the word at `addr`.
    fn count(&mut self, addr: u32) -> Result<(), PeripheralFault> {
        let writes = self.writes.entry(addr & !1).or_default();
        *writes += 1;
        if *writes > 2 {
            return Err(PeripheralFault::Undefined {
                what: "a third write to a flash word between erasures, which SLAU144K section \
                       7.3.3 says can damage it",
            });
        }
        Ok(())
    }

    /// Add `time` to what the block at `block` has been programmed for.
    fn program_for(&mut self, block: u32, time: Time) -> Result<(), PeripheralFault> {
        let programmed = self.programmed.entry(block).or_insert(Time::ZERO);
        *programmed += time;
        if *programmed > TCPT {
            return Err(PeripheralFault::Undefined {
                what: "programming a 64-byte block of flash for longer than tCPT, 10 ms, \
                       between erasures, SLAS735J \"Flash Memory\"",
            });
        }
        Ok(())
    }

    /// The timing generator's clock and its divider, with the time of
    /// `cycles` of fFTG from now. Faults unless fFTG is in range.
    fn end(&mut self, cycles: u64, cx: &mut BusCx) -> Result<(Time, Time), PeripheralFault> {
        let divider = u64::from(self.fctl2 & fctl2::FN) + 1;
        let (source, line) = match self.fctl2 >> 6 {
            0 => (Source::Aclk, Some(Line::Aclk)),
            1 => (Source::Mclk, None),
            _ => (Source::Smclk, Some(Line::Smclk)),
        };
        let tick = match line {
            Some(line) => {
                let Some(tick) = cx.shared::<Shared>().clocks.get(line) else {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the flash timing generator counting a clock that has no \
                               oscillator, which sets FAIL",
                    });
                };
                if tick.phase > cx.time() {
                    return Err(PeripheralFault::Unmodelled {
                        what: "the flash timing generator counting a clock whose crystal is \
                               starting",
                    });
                }
                tick
            }
            None => Tick { hz: cx.clock.hz(), phase: cx.clock.time_of_edge(cx.cycle) },
        };
        let hz = tick.hz / divider;
        if !FTG.contains(&hz) {
            return Err(PeripheralFault::Undefined {
                what: "a flash write or erase with fFTG outside SLAS735J's 257 to 476 kHz, \
                       whose result SLAU144K section 7.3.1.1 calls unpredictable",
            });
        }
        let end = match line {
            Some(_) => tick.nth_after(cx.time(), cycles * divider),
            None => cx.clock.time_of_edge(cx.cycle + cycles * divider),
        };
        self.source = Some(source);
        if let Some(line) = line {
            cx.shared_mut::<Shared>().clocks.count(WHO, Some(line));
        }
        let programming = Time::from_ps(cycles::PROGRAMMING * 1_000_000_000_000 / hz);
        Ok((end, programming))
    }

    /// Start an operation of `cycles` of fFTG, which ends with `effect`.
    fn start(
        &mut self,
        cycles: u64,
        effect: Effect,
        cx: &mut BusCx,
    ) -> Result<Time, PeripheralFault> {
        let (end, programming) = self.end(cycles, cx)?;
        self.pending = Some(Operation { end, effect });
        Ok(programming)
    }

    /// An operation has ended.
    fn finish(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        match self.state {
            State::Block { block, since, phase: Phase::Ending } => {
                self.program_for(block, cx.time() - since)?;
            }
            State::Block { block, since, phase: Phase::Programming } => {
                self.state = State::Block { block, since, phase: Phase::Ready };
                return Ok(());
            }
            State::Busy => self.fctl1 &= !(fctl1::MERAS | fctl1::ERASE),
            State::Idle | State::Block { phase: Phase::Ready, .. } => {
                unreachable!("an operation ends while none is in progress")
            }
        }
        self.state = State::Idle;
        self.source = None;
        cx.shared_mut::<Shared>().clocks.count(WHO, None);
        Ok(())
    }

    /// Set or clear ACCVIFG, which the SFRs request the NMI from.
    fn set_accvifg(&mut self, set: bool, cx: &mut BusCx) {
        self.fctl3 = self.fctl3 & !fctl3::ACCVIFG | if set { fctl3::ACCVIFG } else { 0 };
        if cx.shared::<Shared>().accvifg != set {
            cx.shared_mut::<Shared>().accvifg = set;
        }
    }

    /// A write of `value` to flash at `addr`.
    fn write_memory(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        match self.state {
            State::Idle => {}
            State::Block { block, since, phase: Phase::Ready } => {
                if addr & !(BLOCK - 1) != block {
                    return Err(PeripheralFault::Undefined {
                        what: "a block write that goes on past its block, which SLAU144K \
                               section 7.3.3.4 has software end at the block's border",
                    });
                }
                self.unlocked(&(addr..addr + bytes(size)))?;
                self.count(addr)?;
                self.start(cycles::BLOCK_NEXT, Effect::Program { addr, size, value }, cx)?;
                self.state = State::Block { block, since, phase: Phase::Programming };
                return Ok(());
            }
            _ => {
                return Err(PeripheralFault::Undefined {
                    what: "a write to flash while BUSY, which SLAU144K section 7.3.4 says makes \
                           the result of the operation in progress unpredictable",
                });
            }
        }
        let range = addr..addr + bytes(size);
        let mode = self.fctl1 & fctl1::MODE;
        if mode == 0 {
            self.set_accvifg(true, cx);
            return Ok(());
        }
        let program = Effect::Program { addr, size, value };
        match mode {
            fctl1::WRT => {
                self.unlocked(&range)?;
                self.count(addr)?;
                let programming = self.start(cycles::WORD, program, cx)?;
                self.program_for(addr & !(BLOCK - 1), programming)?;
                self.state = State::Busy;
            }
            fctl1::BLOCK_WRITE => {
                self.unlocked(&range)?;
                self.count(addr)?;
                self.start(cycles::BLOCK_FIRST, program, cx)?;
                let block = addr & !(BLOCK - 1);
                self.state = State::Block { block, since: cx.time(), phase: Phase::Programming };
            }
            fctl1::ERASE => {
                let segment = self.segment(addr);
                self.unlocked(&segment)?;
                self.erase(cycles::SEGMENT_ERASE, vec![segment], cx)?;
            }
            fctl1::ALL_ERASE if self.fctl3 & fctl3::LOCKA == 0 => {
                if self.main.contains(&addr) || self.info.contains(&addr) {
                    self.unlocked(&self.main.clone())?;
                    let ranges = vec![self.main.clone(), self.info.clone()];
                    self.erase(cycles::MASS_ERASE, ranges, cx)?;
                }
            }
            fctl1::ALL_ERASE | fctl1::MERAS => {
                if self.main.contains(&addr) {
                    self.unlocked(&self.main.clone())?;
                    self.erase(cycles::MASS_ERASE, vec![self.main.clone()], cx)?;
                }
            }
            _ => {
                return Err(PeripheralFault::Undefined {
                    what: "a write to flash with FCTL1 selecting none of the modes of SLAU144K \
                           tables 7-1 and 7-2",
                });
            }
        }
        Ok(())
    }

    /// Start erasing `ranges`, which takes `cycles` of fFTG.
    fn erase(
        &mut self,
        cycles: u64,
        ranges: Vec<Range<u32>>,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let erased = |addr: &u32| ranges.iter().any(|range| range.contains(addr));
        self.writes.retain(|addr, _| !erased(addr));
        self.programmed.retain(|addr, _| !erased(addr));
        self.start(cycles, Effect::Erase(ranges), cx)?;
        self.state = State::Busy;
        Ok(())
    }

    /// End a block write, whose next write may come.
    fn end_block(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let State::Block { block, since, phase: Phase::Ready } = self.state else {
            unreachable!("only a block write that is ready ends")
        };
        self.start(cycles::BLOCK_END, Effect::End, cx)?;
        self.state = State::Block { block, since, phase: Phase::Ending };
        Ok(())
    }

    /// What a write of a register faults with while BUSY.
    fn while_busy(register: &str) -> PeripheralFault {
        PeripheralFault::Undefined {
            what: match register {
                "FCTL1" => {
                    "a write to FCTL1 while BUSY, which SLAU144K section 7.3.7 says sets \
                     ACCVIFG without saying whether it takes effect"
                }
                _ => {
                    "a write to FCTL2 while BUSY, which SLAU144K section 7.3.7 says sets \
                     ACCVIFG without saying whether it takes effect"
                }
            },
        }
    }

    fn write_fctl1(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & fctl1::RESERVED != 0 {
            return Err(PeripheralFault::Undefined { what: "setting a reserved bit of FCTL1" });
        }
        if value & (fctl1::EEI | fctl1::EEIEX) != 0 {
            return Err(PeripheralFault::Undefined {
                what: "setting EEI or EEIEX, which SLAU144K table 7-5 says the MSP430G2xx does \
                       not have",
            });
        }
        match self.state {
            State::Idle => self.fctl1 = value,
            State::Block { phase: Phase::Ready, .. } if value == self.fctl1 => {}
            State::Block { phase: Phase::Ready, .. } if value & !fctl1::WRT == 0 => {
                self.fctl1 = value;
                self.end_block(cx)?;
            }
            _ => return Err(Regs::while_busy("FCTL1")),
        }
        Ok(())
    }

    fn write_fctl3(&mut self, value: u8, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if value & fctl3::EMEX != 0 {
            return Err(PeripheralFault::Undefined {
                what: "setting EMEX, after which SLAU144K section 7.3.5 calls the result of the \
                       operation unpredictable",
            });
        }
        if value & !self.fctl3 & (fctl3::FAIL | fctl3::KEYV) != 0 {
            return Err(PeripheralFault::Undefined {
                what: "setting FAIL or KEYV, which the flash controller sets",
            });
        }
        let locked = value & !self.fctl3 & fctl3::LOCK != 0;
        let block = match self.state {
            State::Block { phase: Phase::Ready, .. } => true,
            State::Block { .. } if locked => {
                return Err(PeripheralFault::Undefined {
                    what: "setting LOCK in a block write while WAIT is clear, which SLAU144K \
                           section 7.4.3 does not say the effect of",
                });
            }
            _ => false,
        };
        let locka = (self.fctl3 ^ value) & fctl3::LOCKA;
        self.fctl3 = locka | value & (fctl3::FAIL | fctl3::LOCK | fctl3::KEYV);
        self.set_accvifg(value & fctl3::ACCVIFG != 0, cx);
        if locked && block {
            self.fctl1 &= !fctl1::BLKWRT;
            self.end_block(cx)?;
        }
        Ok(())
    }

    /// A write of `value` to the register `n`, FCTL1 as 0.
    fn write_register(
        &mut self,
        n: usize,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if value & 0xFF00 != FWKEY {
            self.fctl3 |= fctl3::KEYV;
            cx.hold_in_reset(Reset::Software);
            return Ok(());
        }
        let value = value as u8;
        match n {
            0 => self.write_fctl1(value, cx),
            1 if self.state != State::Idle => Err(Regs::while_busy("FCTL2")),
            1 => {
                self.fctl2 = value;
                Ok(())
            }
            _ => self.write_fctl3(value, cx),
        }
    }

    /// FCTL3, with BUSY and WAIT.
    fn fctl3(&self) -> u8 {
        let (busy, wait) = match self.state {
            State::Idle => (0, fctl3::WAIT),
            State::Busy | State::Block { phase: Phase::Ready, .. } => (fctl3::BUSY, fctl3::WAIT),
            State::Block { .. } => (fctl3::BUSY, 0),
        };
        self.fctl3 | busy | wait
    }

    /// The register at `addr`, FCTL1 as 0, if the access may be made.
    fn register(&self, addr: u32, size: Size) -> Result<usize, PeripheralFault> {
        if size != Size::Half {
            return Err(PeripheralFault::Undefined {
                what: "a byte access to an FCTLx register, which SLAU144K section 7.3.7 says \
                       must use word instructions",
            });
        }
        let register = self.addresses.iter().position(|&at| at == addr);
        register.ok_or(PeripheralFault::BadDataAddress { addr })
    }

    fn in_memory(&self, addr: u32) -> bool {
        self.main.contains(&addr) || self.info.contains(&addr)
    }
}

impl MemoryMapped for Regs {
    /// The core reads flash directly, so only a debugger's read of what
    /// memory holds nothing known of comes here: the information memory
    /// as shipped.
    fn read(&mut self, addr: u32, size: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.in_memory(addr) {
            return Err(PeripheralFault::Undefined {
                what: "a read of information memory that nothing has written, which holds what \
                       the chip was shipped with",
            });
        }
        let value = match self.register(addr, size)? {
            0 => self.fctl1,
            1 => self.fctl2,
            _ => self.fctl3(),
        };
        Ok(u32::from(FRKEY | u16::from(value)))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if self.in_memory(addr) {
            return self.write_memory(addr, size, value, cx);
        }
        let n = self.register(addr, size)?;
        self.write_register(n, value, cx)
    }
}

impl Registers for Regs {
    /// CPUOFF, OSCOFF and SCG1 are bits 0, 1 and 3 of the mode, see
    /// [`crate::chip`]. They stop MCLK, ACLK and SMCLK.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        let stops = match self.source {
            Some(Source::Mclk) => 0b0001,
            Some(Source::Aclk) => 0b0010,
            Some(Source::Smclk) => 0b1000,
            None => 0,
        };
        if mode.unwrap_or(0) & stops != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "a low-power mode that stops the flash timing generator's clock during a \
                       write or erase, which SLAU144K section 7.3.1.1 says keeps it on",
            });
        }
        Ok(false)
    }

    /// A PUC leaves KEYV, and no reset changes what the flash has been
    /// through.
    fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
        let aborted = self.state != State::Idle;
        let keyv = self.fctl3 & fctl3::KEYV;
        let writes = std::mem::take(&mut self.writes);
        let programmed = std::mem::take(&mut self.programmed);
        self.clone_from(initial);
        (self.writes, self.programmed, self.aborted) = (writes, programmed, aborted);
        if !reset::por(cause) {
            self.fctl3 |= keyv;
        }
    }
}

#[cfg(test)]
mod tests;
