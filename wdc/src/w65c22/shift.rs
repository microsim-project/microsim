//! The W65C22's shift register, after sections 2.11 to 2.13 and figures
//! 2-6 to 2-12, 4-8 to 4-10 of the datasheet.
//!
//! ACR bits 2 to 4 select the mode, table 2-10. Bit 4 shifts out on CB2,
//! and a clear bit 4 shifts in from it. Bits 2 and 3 choose the clock: T2's
//! low latch, PHI2 or CB1. In the first two the W65C22 drives CB1 as the
//! shift clock, a run of pulses that an access to SR starts.
//!
//! Timing, in the cycles of the model, where cycle c starts at PHI2's
//! falling edge:
//!
//! - After an access to SR in cycle W, CB1 first falls in cycle W+N+2, N being
//!   T2's low latch, and changes every N+2 cycles after. Under PHI2, it first
//!   falls in cycle W+2 and changes every cycle.
//! - Data out changes at the first PHI2 falling edge after CB1 falls, figure
//!   4-8: the cycle after a fall of the W65C22's own clock.
//! - Data in is sampled at the PHI2 rising edge of the first cycle that starts
//!   after CB1 rises, figure 4-9, and must be stable tSR2 before it. The bit
//!   enters the register at the end of that cycle.
//!
//! The figures disagree on when CB1 first falls: figure 2-6 has it half a
//! cycle into W+N+1, figure 2-10 half a cycle into W+N+3, and figures 2-7
//! and 2-11 half a cycle into W+2. The model takes the timeout of T2 after
//! a load in cycle W, W+N+2, as it starts the timers' events at the start
//! of the cycle whose middle the figures show.
// TODO: settle on hardware when CB1 first falls after an access to SR, and
// whether T2's low counter runs freely in the T2 modes rather than starting
// at the access, as the datasheet does not say.

use microsim_core::PeripheralFault;
use microsim_core::finding::Finding;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};

use super::{CB1, CB2, SR, Via};

/// tSR2, the time for which data in on CB2 must be stable before the PHI2
/// rising edge that samples it, table 4-4b. The board's supply is not
/// modelled, so this is the shortest, at 5.0 V.
const T_SR2: Time = Time::from_ps(105_000);

/// What noticed a finding about CB1 or CB2.
const BY: &str = "the W65C22's shift register";

/// A mode of the shift register, from ACR bits 2 to 4. Table 2-10.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Mode(u8);

impl Mode {
    pub(super) fn of(acr: u8) -> Mode {
        Mode((acr >> 2) & 7)
    }

    /// Whether the shift register is on, and has CB1 and CB2.
    pub(super) fn on(self) -> bool {
        self.0 != 0
    }

    /// Whether it shifts out on CB2, rather than in.
    fn out(self) -> bool {
        self.0 & 4 != 0
    }

    /// Whether T2's low latch sets its rate: 001, 100 and 101.
    pub(super) fn under_t2(self) -> bool {
        matches!(self.0, 1 | 4 | 5)
    }

    /// Whether CB1 clocks it from outside: 011 and 111.
    fn external(self) -> bool {
        self.0 & 3 == 3
    }

    /// Whether the W65C22 drives CB1 as the shift clock.
    fn internal(self) -> bool {
        self.on() && !self.external()
    }

    /// Whether it shifts on after eight bits: 100, section 2.13.1.
    fn endless(self) -> bool {
        self.0 == 4
    }
}

/// A run of shift pulses that the W65C22 puts on CB1: falls at cycle
/// `first` and changes every `half` cycles, for eight pulses unless the
/// mode is 100.
#[derive(Clone, Copy, Debug)]
pub(super) struct Run {
    first: u64,
    half: u64,
    /// The bits shifted out, or sampled in, so far.
    shifted: u64,
    /// The pulses whose rise has passed.
    pulses: u64,
}

/// The shift clock on CB1 from outside: CB1's history up to `seen`, its
/// last fall and rise, the cycles in which bits are due to shift, and the
/// count of the SR counter.
#[derive(Clone, Debug)]
pub(super) struct External {
    seen: Time,
    fall: Option<Time>,
    rise: Option<Time>,
    /// Shifting out: the cycles in which CB2 takes the next bit. Shifting
    /// in: the cycles at whose end the next bit enters.
    due: Vec<u64>,
    count: u8,
}

/// The shift register: its bits, which of them are defined, and its clock.
#[derive(Clone, Debug, Default)]
pub(super) struct Shift {
    bits: u8,
    defined: u8,
    run: Option<Run>,
    external: Option<External>,
    /// CB2 as data out.
    cb2: Option<Drive>,
    /// CB1 as last driven.
    cb1_driven: Option<Drive>,
}

impl Shift {
    /// Whether the W65C22's own clock is shifting.
    pub(super) fn running(&self) -> bool {
        self.run.is_some()
    }
}

/// How many of `start`, `start + step`, `start + 2 step` and so on are at
/// or before `cycle`.
fn passed(cycle: u64, start: u64, step: u64) -> u64 {
    if cycle < start { 0 } else { (cycle - start) / step + 1 }
}

/// The first cycle that starts after `time`.
fn cycle_after(time: Time, cx: &BusCx) -> u64 {
    let cycle = cx.clock.edge_at_or_after(time);
    if cx.clock.time_of_edge(cycle) == time { cycle + 1 } else { cycle }
}

/// The time of PHI2's rising edge in `cycle`, halfway through it.
fn middle(cycle: u64, cx: &BusCx) -> Time {
    let (from, to) = (cx.clock.time_of_edge(cycle), cx.clock.time_of_edge(cycle + 1));
    Time::from_ps((from.as_ps() + to.as_ps()) / 2)
}

impl Via {
    pub(super) fn mode(&self) -> Mode {
        Mode::of(self.acr)
    }

    /// Shift out one bit: bit 7 goes to CB2 and back into bit 0. Table
    /// 2-10, note 1.
    fn shift_out(&mut self) {
        let shift = &mut self.shift;
        let high = shift.bits & 0x80 != 0;
        shift.cb2 = Some(match shift.defined & 0x80 != 0 {
            true if high => Drive::High,
            true => Drive::Low,
            false => Drive::Unknown,
        });
        shift.bits = shift.bits.rotate_left(1);
        shift.defined = shift.defined.rotate_left(1);
    }

    /// Shift in the bit on CB2 at PHI2's rising edge in `cycle`: it enters
    /// bit 0, and the others move up. Table 2-10, note 2.
    fn shift_in(&mut self, cycle: u64, cx: &mut BusCx) {
        let net = self.pins.control[3];
        let time = middle(cycle, cx);
        let level = cx.nets.level_at(net, time);
        if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
            cx.report(finding);
        }
        let history = cx.nets.history(net);
        let last = history[history.partition_point(|&(at, _)| at <= time) - 1].0;
        if last != Time::ZERO && last + T_SR2 > time {
            cx.report(Finding::setup_time(net, time, BY));
        }
        let known = matches!(level, Level::High | Level::Low);
        let shift = &mut self.shift;
        shift.bits = shift.bits << 1 | u8::from(level == Level::High);
        shift.defined = shift.defined << 1 | u8::from(known);
    }

    /// Shift what is due by the cycle being processed, and set the flag
    /// after eight bits.
    pub(super) fn shift(&mut self, cx: &mut BusCx) {
        let mode = self.mode();
        if !mode.on() {
            // The flag is held low. Section 2.12.1.
            self.ifr &= !SR;
            return;
        }
        if let Some(run) = self.shift.run {
            self.run_internal(run, mode, cx);
        }
        if self.shift.external.is_some() {
            self.run_external(mode, cx);
        }
    }

    /// Shift under the W65C22's own clock on CB1.
    fn run_internal(&mut self, mut run: Run, mode: Mode, cx: &mut BusCx) {
        let cap = |count: u64| if mode.endless() { count } else { count.min(8) };
        let step = 2 * run.half;
        if mode.out() {
            // CB2 takes a bit in the cycle after each fall. Figure 4-8.
            let due = cap(passed(cx.cycle, run.first + 1, step));
            for _ in run.shifted..due {
                self.shift_out();
            }
            run.shifted = due;
        } else {
            // A bit is sampled in the cycle after each rise, and enters at
            // its end. Figure 4-9.
            let due = cap(passed(cx.cycle, run.first + run.half + 2, step));
            for bit in run.shifted..due {
                self.shift_in(run.first + run.half + 1 + bit * step, cx);
            }
            run.shifted = due;
        }
        run.pulses = cap(passed(cx.cycle, run.first + run.half, step));
        // Shifting out, the flag sets with the eighth rise of CB1, figures
        // 2-10 and 2-11. Shifting in, with the eighth bit in, figures 2-6
        // and 2-7. Mode 100 never sets it. Section 2.13.1.
        let done = run.pulses == 8 && (mode.out() || run.shifted == 8);
        if done && !mode.endless() {
            self.ifr |= SR;
            self.shift.run = None;
        } else {
            self.shift.run = Some(run);
        }
    }

    /// Shift under a clock on CB1 from outside: a fall shifts a bit out,
    /// and a rise shifts one in. The SR counter sets the flag for each
    /// eight bits, and shifting goes on. Sections 2.12.4 and 2.13.4, and
    /// figure 2-12.
    fn run_external(&mut self, mode: Mode, cx: &mut BusCx) {
        let Some(mut external) = self.shift.external.take() else { return };
        let net = self.pins.control[2];
        let history = cx.nets.history(net);
        let two_cycles = 2_000_000_000_000 / cx.clock.hz();
        let short = |since: Option<Time>, time: Time| {
            since.is_some_and(|since| time.as_ps() - since.as_ps() < two_cycles)
        };
        let first = history.partition_point(|&(at, _)| at <= external.seen).max(1);
        let last = history.partition_point(|&(at, _)| at <= cx.time());
        for index in first..last {
            let (before, (time, level)) = (history[index - 1].1, history[index]);
            match (before, level) {
                // tICS and tICW, table 4-4b and figure 4-10.
                (Level::High, Level::Low) => {
                    if short(external.rise, time) {
                        cx.report(Finding::pulse_duration(net, time, BY));
                    }
                    external.fall = Some(time);
                    if mode.out() {
                        external.due.push(cycle_after(time, cx));
                    }
                }
                (Level::Low, Level::High) => {
                    if short(external.fall, time) {
                        cx.report(Finding::pulse_duration(net, time, BY));
                    }
                    external.rise = Some(time);
                    if !mode.out() {
                        external.due.push(cycle_after(time, cx) + 1);
                    }
                }
                _ => {
                    if let Some(finding) = Finding::unclear_input(level, net, time, BY) {
                        cx.report(finding);
                    }
                }
            }
        }
        external.seen = cx.time();
        let due = external.due.iter().take_while(|&&cycle| cycle <= cx.cycle).count();
        for cycle in external.due.drain(..due).collect::<Vec<_>>() {
            if mode.out() {
                self.shift_out();
            } else {
                self.shift_in(cycle - 1, cx);
            }
            external.count += 1;
            if external.count == 8 {
                external.count = 0;
                self.ifr |= SR;
            }
        }
        self.shift.external = Some(external);
    }

    /// The next cycle in which the shift register has something to do.
    pub(super) fn shift_wake(&self, cycle: u64) -> Option<u64> {
        if let Some(run) = self.shift.run {
            let step = 2 * run.half;
            let edges = passed(cycle, run.first, run.half);
            let shift = if self.mode().out() { run.first + 1 } else { run.first + run.half + 2 };
            return [run.first + edges * run.half, shift + run.shifted * step]
                .into_iter()
                .filter(|&at| at > cycle)
                .min();
        }
        self.shift.external.as_ref().and_then(|external| external.due.first().copied())
    }

    /// Drive CB1 as the shift clock where the W65C22 makes it, high but for
    /// the pulses. Section 2.11.
    pub(super) fn drive_cb1(&mut self, cx: &mut BusCx) {
        let mode = self.mode();
        let drive = match self.shift.run {
            _ if !mode.internal() => Drive::HighZ,
            Some(run) if passed(cx.cycle, run.first, run.half) % 2 == 1 => Drive::Low,
            _ => Drive::High,
        };
        if self.shift.cb1_driven != Some(drive) {
            self.shift.cb1_driven = Some(drive);
            cx.drive(self.drivers.cb1, drive);
        }
    }

    /// What drives CB2 while the shift register has it: data out, or
    /// nothing while shifting in.
    pub(super) fn shift_cb2(&self) -> Drive {
        if self.mode().out() { self.shift.cb2.unwrap_or(Drive::Unknown) } else { Drive::HighZ }
    }

    /// Fault where the shift register's use of CB1 and CB2 meets something
    /// else that wants them, which the datasheet does not describe.
    pub(super) fn check_shift(&self, acr: u8, ier: u8) -> Result<(), PeripheralFault> {
        if !Mode::of(acr).on() {
            return Ok(());
        }
        if ier & (CB1 | CB2) != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "CB1's or CB2's interrupt while the shift register has them",
            });
        }
        if acr & 0x02 != 0 {
            return Err(PeripheralFault::Unmodelled {
                what: "latching PB while the shift register has CB1",
            });
        }
        Ok(())
    }

    /// Change the shift register's mode to that of `acr`.
    pub(super) fn set_shift_mode(&mut self, acr: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        let (from, to) = (self.mode(), Mode::of(acr));
        if from == to {
            return Ok(());
        }
        // Mode 100 shifts until the mode changes.
        if self.shift.run.is_some() && !from.endless() {
            return Err(PeripheralFault::Unmodelled {
                what: "a change of the shift register's mode while it shifts",
            });
        }
        self.shift.run = None;
        // Data out is unknown until the first bit. Figures 2-9 to 2-12.
        if to.out() && !(from.on() && from.out()) {
            self.shift.cb2 = None;
        }
        self.shift.external = to.external().then(|| External {
            seen: cx.time(),
            fall: None,
            rise: None,
            due: Vec::new(),
            count: 0,
        });
        // CB1 and CB2 have no edge to give until the PCR has them again.
        self.control[2] = None;
        self.control[3] = None;
        Ok(())
    }

    /// A read of SR in the cycle being processed: what it holds.
    pub(super) fn read_shift(&mut self, cx: &BusCx) -> Result<u8, PeripheralFault> {
        let bits = self.shift.bits;
        if self.shift.defined != 0xFF {
            return Err(PeripheralFault::Undefined {
                what: "the shift register before eight bits were in it",
            });
        }
        self.start_shift(cx)?;
        Ok(bits)
    }

    /// A write of SR in the cycle being processed.
    pub(super) fn write_shift(&mut self, value: u8, cx: &BusCx) -> Result<(), PeripheralFault> {
        self.start_shift(cx)?;
        self.shift.bits = value;
        self.shift.defined = 0xFF;
        Ok(())
    }

    /// An access to SR clears the flag, and starts the counter afresh:
    /// eight pulses on CB1 in the modes that make them, or a count of
    /// eight from outside. Sections 2.12 and 2.13.
    fn start_shift(&mut self, cx: &BusCx) -> Result<(), PeripheralFault> {
        let mode = self.mode();
        if self.shift.run.is_some() {
            return Err(PeripheralFault::Unmodelled {
                what: "an access to the shift register while it shifts",
            });
        }
        self.ifr &= !SR;
        if let Some(external) = &mut self.shift.external {
            external.count = 0;
        }
        if !mode.internal() {
            return Ok(());
        }
        let half = if mode.under_t2() {
            let latch = self.t2_latch.ok_or(PeripheralFault::Undefined {
                what: "T2's low latch, which sets the shift register's rate",
            })?;
            u64::from(latch) + 2
        } else {
            1
        };
        let first = cx.cycle + if mode.under_t2() { half } else { 2 };
        self.shift.run = Some(Run { first, half, shifted: 0, pulses: 0 });
        Ok(())
    }
}
