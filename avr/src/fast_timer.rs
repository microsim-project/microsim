//! The 8-bit high speed Timer/Counter1 of the ATtiny25/45/85, doc2586Q chapter
//! 12, with its dead time generators, chapter 14.
//!
//! As the other timers (`timer.rs`), the timer is not stepped every cycle. It
//! records the cycle up to which it has counted, catches up when a register is
//! accessed, and can say at which cycle it will next raise an interrupt flag.
//! Its `async` function waits for that cycle.
//!
//! It only counts up, through a prescaler of its own from the system clock CK
//! or from the PLL's PCK. The PLL's PCKE selects the clock (section 12.1),
//! which the system model has. It shares the choice as a
//! [`FastClock`](crate::fast_pll::FastClock), and the timer takes it up when it
//! next catches up. On PCK the counts fall on PCK's edges, and a flag raised by
//! one is seen from the CPU's edge at or after it.
//!
//! TIFR, TIMSK and GTCCR it shares with Timer/Counter0. Here are only its own
//! bits of them.
//!
//! The datasheet has no timing diagrams. The model takes what the other timers'
//! have (`timer.rs`): a count that leaves a value does what a match with that
//! value does, so that OC1x is high for OCR1x + 1 counts of a period in PWM
//! mode with COM1x = 1 or 2. Table 12-2 has it stay low with OCR1x at 0.
//!
//! Section 12.2 has the registers pass through synchronisers, which delay a
//! write to TCNT1 by "one and half CPU clock cycles in synchronous mode and at
//! most one CPU clock cycles for asynchronous mode" (section 12.3.3), and the
//! read back of TCNT1 and the flags. The model leaves the delays out: a
//! register acts at the cycle it is accessed, as the other timers' do.
//!
//! Each unit's dead time generator (chapter 14) delays the rising edge of OC1x
//! by DT1xH and that of /OC1x by DT1xL, counted on the timer's clock CK or PCK
//! divided by DTPS1, from the edge of the waveform. An edge within the dead
//! time starts it again, so a pulse shorter than it is lost.
//!
//! The ATtiny15 compatibility mode of chapter 13 is not modelled: the fuses
//! that select it are refused.
// TODO: measure the synchronisers' delays and the counts at which the outputs
// change on hardware.

use microsim_core::PeripheralFault;
use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Signal, Size};
use microsim_core::sim::net::{Drive, DriverId};
use microsim_core::sim::{Clock, first};

use super::Shared;
use crate::fast_pll::FastClock;
use crate::layout::{Layout, ModelledRegister};
use crate::{power, sleep};

// Data-space addresses, on the ATtiny85.
pub const DTPS1: u16 = 0x43;
pub const DT1B: u16 = 0x44;
pub const DT1A: u16 = 0x45;
pub const OCR1B: u16 = 0x4B;
pub const GTCCR: u16 = 0x4C;
pub const OCR1C: u16 = 0x4D;
pub const OCR1A: u16 = 0x4E;
pub const TCNT1: u16 = 0x4F;
pub const TCCR1: u16 = 0x50;
pub const TIFR: u16 = 0x58;
pub const TIMSK: u16 = 0x59;

// Bits of TIFR and TIMSK, sections 12.3.7 and 12.3.8.
pub const TOV: u8 = 1 << 2;
pub const OCFB: u8 = 1 << 5;
pub const OCFA: u8 = 1 << 6;
const FLAGS: u8 = OCFA | OCFB | TOV;

// Bits of TCCR1, section 12.3.1: CTC1, PWM1A, COM1A and CS1.
const TCCR1_CTC: u8 = 1 << 7;
const TCCR1_PWM: u8 = 1 << 6;
const TCCR1_CS: u8 = 0b1111;

// Bits of GTCCR, section 12.3.2: PWM1B, COM1B, FOC1B, FOC1A and PSR1. TSM and
// PSR0 are Timer/Counter0's.
const GTCCR_PWM: u8 = 1 << 6;
const GTCCR_COM: u8 = 0b11 << 4;
const GTCCR_FOC_B: u8 = 1 << 3;
const GTCCR_FOC_A: u8 = 1 << 2;
const GTCCR_PSR: u8 = 1 << 1;
/// The bits of GTCCR that are the timer's.
pub(crate) const GTCCR_BITS: u8 = GTCCR_PWM | GTCCR_COM | GTCCR_FOC_B | GTCCR_FOC_A | GTCCR_PSR;

/// Where COM1x is in TCCR1 and GTCCR.
const COM_SHIFT: u8 = 4;

/// OCR1C after reset, section 12.3.6.
const OCR1C_RESET: u8 = 0xFF;

/// The registers the model implements, sections 12.3.1 to 12.3.8 and 14.1.
pub const REGISTERS: [ModelledRegister; 11] = [
    ModelledRegister { name: "TCCR{n}", bytes: &[TCCR1], reset: Some(0) },
    ModelledRegister { name: "TCNT{n}", bytes: &[TCNT1], reset: Some(0) },
    ModelledRegister { name: "OCR{n}A", bytes: &[OCR1A], reset: Some(0) },
    ModelledRegister { name: "OCR{n}B", bytes: &[OCR1B], reset: Some(0) },
    ModelledRegister { name: "OCR{n}C", bytes: &[OCR1C], reset: Some(OCR1C_RESET as u32) },
    ModelledRegister { name: "DTPS{n}", bytes: &[DTPS1], reset: Some(0) },
    ModelledRegister { name: "DT{n}A", bytes: &[DT1A], reset: Some(0) },
    ModelledRegister { name: "DT{n}B", bytes: &[DT1B], reset: Some(0) },
    ModelledRegister { name: "GTCCR", bytes: &[GTCCR], reset: Some(0) },
    ModelledRegister { name: "TIFR{n}", bytes: &[TIFR], reset: Some(0) },
    ModelledRegister { name: "TIMSK{n}", bytes: &[TIMSK], reset: Some(0) },
];

/// The interrupt vector numbers of the timer on a device.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Vectors {
    pub compa: u32,
    pub compb: u32,
    pub ovf: u32,
}

impl Vectors {
    /// Each flag's bit in TIFR with its vector.
    fn by_flag(self) -> [(u8, u32); 3] {
        let Vectors { compa, compb, ovf } = self;
        [(TOV, ovf), (OCFA, compa), (OCFB, compb)]
    }
}

/// The compare units, A, B and C, by their index in [`Counter::ocr`].
const A: usize = 0;
const B: usize = 1;
const C: usize = 2;

/// The compare units with an output, with the flag that each raises. Unit C
/// sets TOP instead.
const UNITS: [(usize, u8); 2] = [(A, OCFA), (B, OCFB)];

// What a count does besides raising flags, in the bits above them.
/// The shift of the bits that say which units' waveforms the count raised.
const ROSE: u32 = 8;
/// The shift of the bits that say which units' waveforms the count lowered.
const FELL: u32 = 10;
/// The count changed a waveform.
const OUTPUT: u32 = 0b1111 << ROSE;

/// The counter and its waveforms, separate from the bookkeeping, so that the
/// same code advances the real timer and predicts its future.
#[derive(Clone, Copy, Debug)]
struct Counter {
    tcnt: u8,
    /// OCR1A, OCR1B and OCR1C as the counter compares with them.
    ocr: [u8; 3],
    /// OCR1A and OCR1B as last written, which a unit in PWM mode takes as the
    /// counter leaves TOP (section 12.2.2).
    buffer: [u8; 2],
    /// CTC1: a match with OCR1C clears the counter, as it does in PWM mode.
    ctc: bool,
    /// PWM1A and PWM1B.
    pwm: [bool; 2],
    /// COM1A and COM1B.
    com: [u8; 2],
    /// The units whose compare register or TCNT1 was written, or the timer
    /// reset, since the last count, one bit each. The next count ignores their
    /// matches: "A compare match does only occur if Timer/Counter1 counts to
    /// the OCR1A value" (section 12.3.4), and so for the others.
    blocked: u8,
    /// The waveforms OC1A and OC1B, one bit each.
    oc: u8,
}

/// All bits of [`Counter::blocked`].
const ALL: u8 = 0b111;

impl Counter {
    /// Whether either unit makes a PWM waveform.
    fn is_pwm(&self) -> bool {
        self.pwm != [false; 2]
    }

    /// Count once and return what the count does: the flags it raises, and the
    /// changes of the waveforms.
    ///
    /// Section 12.2: "In the normal mode an overflow interrupt (TOV1) is
    /// generated when Timer/Counter1 counts from $FF to $00, while in the PWM
    /// mode the overflow interrupt is generated when Timer/Counter1 counts
    /// either from $FF to $00 or from OCR1C to $00."
    fn tick(&mut self) -> u32 {
        let value = self.tcnt;
        let blocked = std::mem::take(&mut self.blocked);
        let matches = |x: usize| blocked & 1 << x == 0 && value == self.ocr[x];
        let matched = [matches(A), matches(B)];
        let clears = matches(C) && (self.ctc || self.is_pwm());
        self.tcnt = if clears { 0 } else { value.wrapping_add(1) };
        let mut events = 0;
        if value == 0xFF || clears && self.is_pwm() {
            events |= u32::from(TOV);
        }
        let before = self.oc;
        for (x, flag) in UNITS {
            if matched[x] {
                events |= u32::from(flag);
            }
            if clears && self.pwm[x] {
                self.ocr[x] = self.buffer[x];
            }
            self.oc = self.waveform(x, matched[x], self.tcnt == 0);
        }
        events | u32::from(self.oc & !before) << ROSE | u32::from(before & !self.oc) << FELL
    }

    /// The waveforms after a count, where it is of unit `x`, and leaves a match
    /// or reaches 0.
    ///
    /// Outside PWM a match toggles, clears or sets OC1x (table 12-4). In PWM
    /// mode COM1x = 1 and 2 clear it on a match and set it at 0, and 3 the
    /// other way round (table 12-1). Table 12-2 has it held with OCR1x at 0, as
    /// after a match, and at OCR1C, as at 0.
    fn waveform(&self, x: usize, matched: bool, bottom: bool) -> u8 {
        let bit = 1 << x;
        let to = |high: bool| if high { self.oc | bit } else { self.oc & !bit };
        match (self.pwm[x], self.com[x]) {
            (false, 1) if matched => self.oc ^ bit,
            (false, 2) if matched => to(false),
            (false, 3) if matched => to(true),
            (true, com @ 1..) if bottom => to((self.ocr[x] != 0) == (com != 3)),
            (true, com @ 1..) if matched => to(com == 3),
            _ => self.oc,
        }
    }

    /// Counts until the counter holds a value at which the following count does
    /// something other than add one.
    fn quiet(&self) -> u64 {
        if self.blocked != 0 {
            return 0;
        }
        let above = self.ocr.iter().filter(|&&ocr| ocr >= self.tcnt);
        u64::from(above.fold(0xFF, |least, &ocr| least.min(ocr)) - self.tcnt)
    }

    /// Count `ticks` times, calling `act(events, n)` for the n-th count
    /// (starting at 1) whenever it does more than count. Stops early when
    /// `act` returns false. Runs of counts where nothing happens are skipped in
    /// one step.
    fn advance(&mut self, ticks: u64, mut act: impl FnMut(u32, u64) -> bool) {
        let mut done = 0;
        while done < ticks {
            let quiet = self.quiet();
            if quiet > 0 {
                let skip = quiet.min(ticks - done);
                self.tcnt += skip as u8;
                done += skip;
            } else {
                let events = self.tick();
                done += 1;
                if events != 0 && !act(events, done) {
                    return;
                }
            }
        }
    }
}

/// The outputs, each by its unit and whether it is the complementary one: OC1A,
/// /OC1A, OC1B and /OC1B.
pub const PINS: [(usize, bool); 4] = [(A, false), (A, true), (B, false), (B, true)];

#[derive(Clone, Debug)]
pub struct FastTimer {
    counter: Counter,
    tccr: u8,
    /// PWM1B and COM1B.
    gtccr: u8,
    timsk: u8,
    tifr: u8,
    dtps: u8,
    /// DT1A and DT1B.
    dt: [u8; 2],
    /// For each bit of TIFR, the cycle at which its flag was raised.
    raised_at: [u64; 8],
    /// The cycle up to which the counter has been advanced.
    synced: u64,
    /// The clock the timer counts on, as it last took it up.
    clock: FastClock,
    /// The edge of that clock from which the prescaler counts, where PSR1 or a
    /// change of clock last reset it.
    prescaled_from: u64,
    /// Whether PRR stops the timer.
    stopped: bool,
    /// For each unit, the edge of the timer's clock at which its dead time
    /// ends, from the last edge of its waveform.
    settles_at: [Option<u64>; 2],
    /// The driver of the net to the pin of each output, in the order of
    /// [`PINS`], for those that have a pin.
    outputs: [Option<DriverId>; 4],
    /// What each output's driver was last asked to do.
    driven: [Drive; 4],
    layout: Layout,
    vectors: Vectors,
}

impl FastTimer {
    /// The timer as after reset, with its registers and vectors where a device
    /// has them, and its outputs, in the order of [`PINS`], driven by
    /// `outputs`.
    pub fn placed(layout: Layout, vectors: Vectors, outputs: [Option<DriverId>; 4]) -> Self {
        FastTimer {
            counter: Counter {
                tcnt: 0,
                ocr: [0, 0, OCR1C_RESET],
                buffer: [0; 2],
                ctc: false,
                pwm: [false; 2],
                com: [0; 2],
                blocked: ALL,
                oc: 0,
            },
            tccr: 0,
            gtccr: 0,
            timsk: 0,
            tifr: 0,
            dtps: 0,
            dt: [0; 2],
            raised_at: [0; 8],
            synced: 0,
            clock: FastClock::System,
            prescaled_from: 0,
            stopped: false,
            settles_at: [None; 2],
            outputs,
            driven: [Drive::HighZ; 4],
            layout,
            vectors,
        }
    }

    /// Edges of the timer's clock per count, or `None` while the timer is
    /// stopped. Table 12-5: CS13:0 from 1 to 15 divide CK or PCK by 1 to 16384.
    fn division(&self) -> Option<u64> {
        match self.tccr & TCCR1_CS {
            0 => None,
            cs => Some(1 << (cs - 1)),
        }
    }

    /// Edges of the timer's clock per count of the dead time generators. Table
    /// 14-1: DTPS1 divides the clock by 1, 2, 4 or 8.
    fn dead_time_division(&self) -> u64 {
        1 << self.dtps
    }

    /// Catch up with every count at or before `cycle`. The counts fall on the
    /// edges of the timer's clock a whole number of divisions after the
    /// prescaler's reset.
    fn count(&mut self, cycle: u64, clock: &Clock) {
        debug_assert!(cycle >= self.synced, "timer asked to go backwards");
        let ticking = self.clock != FastClock::Stopped;
        if let Some(division) = self.division().filter(|_| ticking) {
            let from = self.prescaled_from;
            let first = (self.clock.edges_by(self.synced, clock) - from) / division;
            let ticks = (self.clock.edges_by(cycle, clock) - from) / division - first;
            let (dt, dead_time_division) = (self.dt, self.dead_time_division());
            let (tifr, raised_at) = (&mut self.tifr, &mut self.raised_at);
            let (settles_at, timer_clock) = (&mut self.settles_at, self.clock);
            self.counter.advance(ticks, |events, n| {
                let edge = from + (first + n) * division;
                // Chapter 14: "The counter is loaded with a 4-bit DT1xH or
                // DT1xL value from DT1x I/O register, depending on the edge of
                // the PWM generator output".
                for (x, settles_at) in settles_at.iter_mut().enumerate() {
                    let changed = |shift: u32| events >> (shift + x as u32) & 1 != 0;
                    let dead_time = match (changed(ROSE), changed(FELL)) {
                        (true, _) => dt[x] >> 4,
                        (_, true) => dt[x] & 0xF,
                        _ => continue,
                    };
                    *settles_at = Some(edge + u64::from(dead_time) * dead_time_division);
                }
                let raised = events as u8 & !*tifr;
                for (bit, raised_at) in raised_at.iter_mut().enumerate() {
                    if raised & 1 << bit != 0 {
                        *raised_at = timer_clock.cycle_of(edge, clock);
                    }
                }
                *tifr |= raised;
                true
            });
        }
        self.synced = cycle;
    }

    /// Catch up with every count at or before `cycle`, then take up the clock
    /// that the PLL's PCKE selects.
    ///
    /// The datasheet does not say what changing the clock does to a running
    /// timer: "It is highly recommended that Timer/Counter1 is stopped whenever
    /// the LSM bit is changed" (section 12.3.9), and section 12.2.1 sets PCKE
    /// up before the timer starts. The model faults, and restarts the prescaler
    /// on the new clock of a stopped timer.
    fn catch_up(&mut self, cycle: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.count(cycle, cx.clock);
        let selected = cx.shared::<Shared>().fast_clock;
        let mut changed = false;
        if selected != self.clock {
            changed = !selected.continues(&self.clock);
            self.clock = selected;
            if changed {
                self.prescaled_from = selected.edges_by(cycle, cx.clock);
                self.settles_at = [None; 2];
            }
        }
        self.outputs_drive(cx);
        if self.division().is_none() {
            return Ok(());
        }
        if changed {
            return Err(PeripheralFault::Unmodelled {
                what: "changing Timer/Counter1's clock while it counts (PLLCSR)",
            });
        }
        let unusable = self.clock.unusable(3, cycle, cx.clock);
        unusable.map_or(Ok(()), |what| Err(PeripheralFault::Undefined { what }))
    }

    /// Whether /OC1x of unit `x` is connected: table 12-1, with COM1x = 1 in
    /// PWM mode.
    fn is_paired(&self, x: usize) -> bool {
        self.counter.pwm[x] && self.counter.com[x] == 1
    }

    /// The outputs of unit `x`'s dead time generator, OC1x and /OC1x, at edge
    /// `edge` of the timer's clock.
    fn generator(&self, x: usize, edge: u64) -> (bool, bool) {
        let high = self.counter.oc & 1 << x != 0;
        let settled = !self.is_paired(x) || self.settles_at[x].is_none_or(|at| edge >= at);
        (high && settled, !high && settled)
    }

    /// Whether output `i` of [`PINS`] is connected to its pin.
    fn is_connected(&self, i: usize) -> bool {
        let (x, complementary) = PINS[i];
        self.counter.com[x] != 0 && (!complementary || self.is_paired(x))
    }

    /// Drive each output's pin with what the timer connects to it, and leave it
    /// to the port otherwise (table 10-5). The change is at the cycle the timer
    /// has caught up to.
    fn outputs_drive(&mut self, cx: &mut BusCx) {
        let edge = self.clock.edges_by(self.synced, cx.clock);
        for (i, (x, complementary)) in PINS.into_iter().enumerate() {
            let Some(driver) = self.outputs[i] else { continue };
            let (oc, oc_complement) = self.generator(x, edge);
            let high = if complementary { oc_complement } else { oc };
            let drive = match (self.is_connected(i), high) {
                (false, _) => Drive::HighZ,
                (true, true) => Drive::High,
                (true, false) => Drive::Low,
            };
            if drive != self.driven[i] {
                self.driven[i] = drive;
                cx.drive(driver, drive);
            }
        }
    }

    /// The cycle at which a count next has one of the events `wanted`, assuming
    /// no register is written before then.
    fn next_event(&self, wanted: u32, clock: &Clock) -> Option<u64> {
        let division = self.division()?;
        if wanted == 0 || self.clock == FastClock::Stopped {
            return None;
        }
        let mut counter = self.counter;
        let mut found = None;
        let from = self.prescaled_from;
        let first = (self.clock.edges_by(self.synced, clock) - from) / division;
        // Any event that can happen at all happens within three trips around
        // the counter, of which the first may be past TOP and the second end
        // with the buffers.
        counter.advance(3 << 8, |events, n| {
            if events & wanted != 0 {
                found = Some(from + (first + n) * division);
            }
            found.is_none()
        });
        found.map(|edge| self.clock.cycle_of(edge, clock))
    }

    /// Interrupt requests visible to the CPU at the instruction boundary at
    /// `cycle`, one bit per vector. A flag raised at one clock edge is seen by
    /// the interrupt logic from the next edge on, as the other timers'.
    fn requests(&self, cycle: u64) -> u64 {
        let pending = self.tifr & self.timsk;
        let visible =
            |bit: u8| pending & bit != 0 && self.raised_at[bit.trailing_zeros() as usize] < cycle;
        let vectors = self.vectors.by_flag().into_iter().filter(|&(bit, _)| visible(bit));
        vectors.fold(0, |lines, (_, vector)| lines | 1 << vector)
    }

    /// The next cycle after `cycle` at which [`FastTimer::requests`] or an
    /// output can change without a register access. The timer must have caught
    /// up to `cycle`.
    fn next_wake(&self, cycle: u64, clock: &Clock) -> Option<u64> {
        debug_assert_eq!(self.synced, cycle);
        // Flags already raised but not yet visible.
        let pending = (0..8)
            .filter(|&bit| self.tifr & self.timsk & 1 << bit != 0 && self.raised_at[bit] >= cycle)
            .map(|bit| self.raised_at[bit] + 1);
        let raised = self.next_event(u32::from(self.timsk & !self.tifr), clock);
        let connected = (0..PINS.len()).any(|i| self.outputs[i].is_some() && self.is_connected(i));
        let changed = self.next_event(if connected { OUTPUT } else { 0 }, clock);
        let edge = self.clock.edges_by(cycle, clock);
        let settles = (0..2)
            .filter(|&x| self.is_paired(x))
            .filter_map(|x| self.settles_at[x].filter(|&at| at > edge))
            .map(|at| self.clock.cycle_of(at, clock));
        pending.chain(raised.map(|raised| raised + 1)).chain(changed).chain(settles).min()
    }

    /// Fault an access of the CPU to a register that the timer shares while PRR
    /// stops it, unless it is `harmless`: see
    /// [`Timer::stopped_check`](crate::timer::Timer::stopped_check).
    fn stopped_check(&self, harmless: bool, cx: &BusCx) -> Result<(), PeripheralFault> {
        if self.stopped && !harmless && !cx.outside() {
            return Err(PeripheralFault::Undefined { what: power::STOPPED_ACCESS });
        }
        Ok(())
    }

    fn register_read(&mut self, addr: u16, cx: &mut BusCx) -> Result<u8, PeripheralFault> {
        self.catch_up(cx.cycle, cx)?;
        Ok(match self.layout.model(addr) {
            TIFR => {
                self.stopped_check(self.tifr == 0, cx)?;
                self.layout.flags_read(self.tifr)
            }
            TIMSK => {
                self.stopped_check(self.timsk == 0, cx)?;
                self.layout.flags_read(self.timsk)
            }
            // Section 12.3.2: FOC1x and PSR1 always read as zero.
            GTCCR => {
                self.stopped_check(self.gtccr == 0, cx)?;
                self.gtccr
            }
            TCCR1 => self.tccr,
            TCNT1 => self.counter.tcnt,
            // Section 12.2.2: "the most recently written value always will read
            // out of OCR1A or OCR1B".
            OCR1A => self.counter.buffer[A],
            OCR1B => self.counter.buffer[B],
            OCR1C => self.counter.ocr[C],
            DTPS1 => self.dtps,
            DT1A => self.dt[A],
            DT1B => self.dt[B],
            addr => unreachable!("not a Timer/Counter1 register: {addr:#x}"),
        })
    }

    /// Write a register. The new value takes effect at the clock edge
    /// `cx.cycle`. A count at that same edge still sees the old value, and a
    /// write to TCNT1 wins over it.
    fn register_write(
        &mut self,
        addr: u16,
        value: u8,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.catch_up(cx.cycle, cx)?;
        match self.layout.model(addr) {
            // Flags are cleared by writing 1 to them (section 12.3.8).
            TIFR => {
                let cleared = self.layout.flags_written(value) & self.tifr;
                self.stopped_check(cleared == 0, cx)?;
                self.tifr &= !cleared;
            }
            TIMSK => {
                let timsk = self.layout.flags_written(value) & FLAGS;
                self.stopped_check(timsk == self.timsk, cx)?;
                self.timsk = timsk;
            }
            GTCCR => {
                let value = value & GTCCR_BITS;
                self.stopped_check(value == self.gtccr, cx)?;
                self.configure(self.tccr, value & (GTCCR_PWM | GTCCR_COM))?;
                // "If COM1B1 and COM1B0 written in the same cycle as FOC1B, the
                // new settings will be used."
                self.force(value & GTCCR_FOC_A != 0, A);
                self.force(value & GTCCR_FOC_B != 0, B);
                if value & GTCCR_PSR != 0 {
                    self.prescaled_from = self.clock.edges_by(cx.cycle, cx.clock);
                }
            }
            TCCR1 => {
                self.configure(value, self.gtccr)?;
                // Now it counts, on a clock that may not do.
                self.catch_up(cx.cycle, cx)?;
            }
            TCNT1 => {
                self.counter.tcnt = value;
                self.counter.blocked = ALL;
            }
            OCR1A => self.ocr_write(A, value),
            OCR1B => self.ocr_write(B, value),
            OCR1C => {
                self.counter.ocr[C] = value;
                self.compare_block(C);
            }
            DTPS1 => self.dtps = value & 0b11,
            addr @ (DT1A | DT1B) => {
                let mut dt = self.dt;
                dt[if addr == DT1A { A } else { B }] = value;
                self.dead_time_check(&self.counter, dt)?;
                self.dt = dt;
            }
            addr => unreachable!("not a Timer/Counter1 register: {addr:#x}"),
        }
        self.outputs_drive(cx);
        Ok(())
    }

    /// Write OCR1x of unit `x`. Section 12.2.2: in PWM mode "the data value is
    /// first transferred to a temporary location. The value is latched into
    /// OCR1A or OCR1B when the Timer/Counter reaches OCR1C."
    fn ocr_write(&mut self, x: usize, value: u8) {
        self.counter.buffer[x] = value;
        if !self.counter.pwm[x] {
            self.counter.ocr[x] = value;
            self.compare_block(x);
        }
    }

    /// The counter did not count to a compare register that was written with
    /// its value.
    fn compare_block(&mut self, x: usize) {
        if self.counter.ocr[x] == self.counter.tcnt {
            self.counter.blocked |= 1 << x;
        }
    }

    /// A forced compare of unit `x`, where `forced`, changes OC1x as COM1x
    /// says, without a flag. It "is not in use" in PWM mode (section 12.3.2).
    fn force(&mut self, forced: bool, x: usize) {
        if forced && !self.counter.pwm[x] {
            self.counter.oc = self.counter.waveform(x, true, false);
        }
    }

    /// Take up TCCR1, and PWM1B and COM1B of GTCCR.
    ///
    /// What the datasheet does not cover faults: a unit outside PWM mode with
    /// its output connected while the other makes the counter count for PWM.
    fn configure(&mut self, tccr: u8, gtccr: u8) -> Result<(), PeripheralFault> {
        let mut counter = self.counter;
        counter.ctc = tccr & TCCR1_CTC != 0;
        counter.pwm = [tccr & TCCR1_PWM != 0, gtccr & GTCCR_PWM != 0];
        counter.com = [tccr, gtccr].map(|register| register >> COM_SHIFT & 0b11);
        if counter.is_pwm() && (0..2).any(|x| !counter.pwm[x] && counter.com[x] != 0) {
            return Err(PeripheralFault::Undefined {
                what: "a Timer/Counter1 compare output outside PWM mode while the counter counts \
                       for PWM (PWM1x, COM1x)",
            });
        }
        self.dead_time_check(&counter, self.dt)?;
        // A unit that leaves PWM mode has no temporary location.
        for x in [A, B] {
            if !counter.pwm[x] {
                counter.ocr[x] = counter.buffer[x];
            }
        }
        self.counter = counter;
        (self.tccr, self.gtccr) = (tccr, gtccr);
        Ok(())
    }

    /// Fault a dead time for an OC1x that is connected in PWM mode without its
    /// /OC1x: chapter 14 describes the dead times of the pair only.
    fn dead_time_check(&self, counter: &Counter, dt: [u8; 2]) -> Result<(), PeripheralFault> {
        if (0..2).any(|x| counter.pwm[x] && counter.com[x] > 1 && dt[x] >> 4 != 0) {
            return Err(PeripheralFault::Unmodelled {
                what: "a dead time for a Timer/Counter1 output without its complementary output \
                       (DT1x, COM1x)",
            });
        }
        Ok(())
    }
}

/// Timer/Counter1 with its registers and vectors where a device has them, and
/// its outputs, in the order of [`PINS`], driven by `outputs`.
pub fn placed(
    layout: Layout,
    vectors: Vectors,
    outputs: [Option<DriverId>; 4],
) -> Async<FastTimer> {
    Async::new(FastTimer::placed(layout, vectors, outputs), behaviour)
}

/// Catch up, and again whenever an interrupt request or an output pin can
/// change: at the cycle a flag that is enabled becomes visible, at a count that
/// changes a connected output, as a dead time ends, and after a write or a
/// handler entry, which can move those cycles.
async fn behaviour(cx: Cx<FastTimer>) {
    loop {
        let wake = cx.access(|timer, bus| {
            let cycle = bus.cycle.max(timer.synced);
            if let Err(fault) = timer.catch_up(cycle, bus) {
                bus.fault(fault);
            }
            timer.next_wake(cycle, bus.clock)
        });
        first(std::iter::once(cx.written()).chain(wake.map(|cycle| cx.until(cycle)))).await;
    }
}

impl MemoryMapped for FastTimer {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        self.register_read(addr as u16, cx).map(u32::from)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        debug_assert_eq!(size, Size::Byte, "the AVR bus makes byte accesses only");
        self.register_write(addr as u16, value as u8, cx)
    }
}

impl Registers for FastTimer {
    fn interrupts(&self, cycle: u64) -> u64 {
        self.requests(cycle)
    }

    /// The CPU has started the handler for `vector`, which clears its flag.
    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> bool {
        if let Err(fault) = self.catch_up(cx.cycle.max(self.synced), cx) {
            cx.fault(fault);
        }
        let before = self.tifr;
        let flags = self.vectors.by_flag().into_iter().filter(|&(_, own)| own == vector);
        self.tifr &= !flags.fold(0, |all, (flag, _)| all | flag);
        self.tifr != before
    }

    /// Table 7-1: clkPCK runs in idle mode only.
    fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
        if sleep::stops_io(mode) && self.division().is_some() && self.clock != FastClock::System {
            return Err(PeripheralFault::Unmodelled {
                what: "a sleep mode with Timer/Counter1 running from the PLL (PLLCSR PCKE)",
            });
        }
        Ok(false)
    }

    /// Its prescaler is its own, so it stands with it.
    fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
        let from_pll = self.division().is_some() && self.clock != FastClock::System;
        if signal == power::STOP && from_pll {
            return Err(PeripheralFault::Unmodelled {
                what: "stopping the clock of Timer/Counter1 while it runs from the PLL (PRR, \
                       PLLCSR PCKE)",
            });
        }
        if [power::STOP, power::START].contains(&signal) {
            self.stopped = signal == power::STOP;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests;
