//! The synchronous 4-bit binary counter with direct clear that the 74LS161,
//! 74HC161 and 74HCT161 share.
//!
//! Each chip's module says what its datasheet gives. This is what they
//! have in common:
//!
//! - CLR is active low and acts at once, whatever CLK does: it clears the
//!   count. While CLR is high, on a rising edge of CLK, the counter takes A to
//!   D while LOAD is low, whatever the count enables do. While LOAD is high, it
//!   counts up, from 15 to 0, if ENP and ENT are both high, and holds its count
//!   if either is low. RCO is high while ENT is high and the count is 15.
//! - The inputs are checked around the edges at which they decide anything:
//!   LOAD at every edge, A to D at an edge that loads, and ENP and ENT at an
//!   edge that does not. Pulse durations, setup and hold times and a clock
//!   frequency that are missed are findings. A width for CLK high is checked
//!   only where the chip's datasheet gives one. The frequency is that between
//!   the edges that clock the counter while CLR is high. The model still acts
//!   on such an input as if it had been met.
//! - The outputs are driven from power-up, to levels nobody knows until the
//!   counter is loaded or cleared. A count that is partly unknown still counts:
//!   a bit whose carry in is known stays known. A data input at a level nobody
//!   knows is loaded as a bit nobody knows. While CLR floats or is at a level
//!   nobody knows, so is the count. A CLR, LOAD, ENP, ENT or data input that
//!   floats or is at a level nobody knows when an edge samples it is a finding.
//! - RCO follows whichever of the count and ENT changed, after the longest of
//!   their delays.

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, Electrical, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};
use microsim_logic::bits::drive;
use microsim_logic::check::{check_frequency, check_pulse};
use microsim_logic::{Delays, In, Out};

/// The electrical characteristics of the model's drivers.
// TODO: the values from the datasheet.
const ELECTRICAL: Electrical = Electrical::PLACEHOLDER;

/// The nets of the counter's pins, bit 0 the least significant.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Pins {
    pub clr: NetId,
    pub clk: NetId,
    pub load: NetId,
    pub enp: NetId,
    pub ent: NetId,
    pub data: [NetId; 4],
    pub q: [NetId; 4],
    pub rco: NetId,
}

/// The counter's propagation delays.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Timing {
    /// From CLK to any Q, whether LOAD is high or low.
    pub clock_to_q: Delays,
    /// From CLK to RCO.
    pub clock_to_rco: Delays,
    /// From ENT to RCO.
    pub ent_to_rco: Delays,
    /// From CLR to any Q.
    pub clear_to_q: Time,
    /// From CLR to RCO.
    pub clear_to_rco: Time,
}

/// What the counter asks of its inputs.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Requirements {
    /// The clock frequency, at most.
    pub max_clock_hz: u64,
    /// CLK low.
    pub clock_low: Time,
    /// CLK high, if the datasheet gives it.
    pub clock_high: Option<Time>,
    /// CLR low.
    pub clear_pulse: Time,
    /// A to D before CLK↑.
    pub data_before_clk: Time,
    /// ENP or ENT before CLK↑.
    pub enable_before_clk: Time,
    /// LOAD before CLK↑, low or in its inactive state alike.
    pub load_before_clk: Time,
    /// CLR in its inactive state before CLK↑.
    pub clr_before_clk: Time,
    /// A to D after CLK↑.
    pub data_after_clk: Time,
    /// ENP or ENT after CLK↑.
    pub enable_after_clk: Time,
    /// LOAD after CLK↑.
    pub load_after_clk: Time,
}

/// What findings name the counter's pins and requirements by.
pub(crate) struct Names {
    pub clr: &'static str,
    pub clk: &'static str,
    pub load: &'static str,
    /// ENP, then ENT: the input, before CLK↑ and after CLK↑.
    pub enables: [[&'static str; 3]; 2],
    /// A to D: the input, before CLK↑ and after CLK↑, and the output.
    pub data: [[&'static str; 4]; 4],
    pub rco: &'static str,
    pub clr_low: &'static str,
    pub clk_low: &'static str,
    pub clk_high: &'static str,
    pub clk_frequency: &'static str,
    pub clr_before_clk: &'static str,
    pub load_before_clk: &'static str,
    pub load_after_clk: &'static str,
}

/// A count, bit 0 for QA, each bit `None` if nobody knows it.
type Count = [Option<bool>; 4];

/// The count after `count`, bit 0 the least significant, from all ones to
/// 0. A bit is known while it and its carry in are, or while its carry in
/// is known to be 0.
pub(crate) fn next<const N: usize>(count: [Option<bool>; N]) -> [Option<bool>; N] {
    let mut carry = Some(true);
    count.map(|bit| {
        let next = match (bit, carry) {
            (Some(bit), Some(carry)) => Some(bit ^ carry),
            (_, Some(false)) => bit,
            _ => None,
        };
        carry = match (bit, carry) {
            (Some(false), _) | (_, Some(false)) => Some(false),
            (Some(true), Some(true)) => Some(true),
            _ => None,
        };
        next
    })
}

/// RCO for `count` while ENT is at `ent`: high while ENT is high and the
/// count is 15, low while either is known not to be.
fn ripple_carry(count: Count, ent: Option<bool>) -> Drive {
    let all = count.into_iter().chain([ent]);
    if all.clone().any(|bit| bit == Some(false)) {
        Drive::Low
    } else if all.into_iter().all(|bit| bit == Some(true)) {
        Drive::High
    } else {
        Drive::Unknown
    }
}

/// The bit a data input gives the counter: none for a level nobody knows.
/// A floating input is a finding, and reads as low.
fn take(input: In) -> Option<bool> {
    match input.level() {
        Level::Unknown => None,
        _ => Some(input.is_high()),
    }
}

/// Put a counter on the board.
pub(crate) fn add(
    sim: &mut Builder,
    pins: Pins,
    names: &'static Names,
    timing: Timing,
    required: Requirements,
) {
    let clk = In::new(sim, pins.clk).named(names.clk);
    let mut data = [clk; 4];
    let mut q = Vec::with_capacity(4);
    for (index, [name, .., q_name]) in names.data.into_iter().enumerate() {
        data[index] = In::new(sim, pins.data[index]).named(name);
        q.push(Out::delayed(sim, pins.q[index], Time::ZERO, ELECTRICAL).push_pull(sim, q_name));
    }
    let enables = [(pins.enp, names.enables[0][0]), (pins.ent, names.enables[1][0])]
        .map(|(net, name)| In::new(sim, net).named(name));
    let counter = Counter {
        clr: In::new(sim, pins.clr).named(names.clr),
        clk,
        load: In::new(sim, pins.load).named(names.load),
        enables,
        data,
        q,
        rco: Out::delayed(sim, pins.rco, Time::ZERO, ELECTRICAL).push_pull(sim, names.rco),
        names,
        timing,
        required,
        count: [None; 4],
        before: Levels::UNKNOWN,
        clocked_at: None,
        loaded_at: None,
        enabled_at: None,
    };
    sim.spawn_powered(move |cx| {
        let mut counter = counter.clone();
        async move {
            counter.power_up();
            loop {
                // Changes are found here rather than waited for one by one, so
                // that changes at the same instant are all seen.
                first(counter.inputs().map(In::changed)).await;
                counter.step(cx);
            }
        }
    });
}

/// The levels of the counter's inputs at one instant.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Levels {
    clr: Level,
    clk: Level,
    load: Level,
    /// ENP, then ENT.
    enables: [Level; 2],
    data: [Level; 4],
}

impl Levels {
    /// The levels before the task has looked.
    const UNKNOWN: Levels = Levels {
        clr: Level::Unknown,
        clk: Level::Unknown,
        load: Level::Unknown,
        enables: [Level::Unknown; 2],
        data: [Level::Unknown; 4],
    };
}

/// A counter on the board: its pins, its count and what its task has seen
/// of its inputs.
#[derive(Clone)]
struct Counter {
    clr: In,
    clk: In,
    load: In,
    /// ENP, then ENT.
    enables: [In; 2],
    data: [In; 4],
    q: Vec<Out>,
    rco: Out,
    names: &'static Names,
    timing: Timing,
    required: Requirements,
    count: Count,
    /// The levels of the inputs before this instant's changes.
    before: Levels,
    /// When CLK last counted at all, for the hold time of LOAD.
    clocked_at: Option<Time>,
    /// When CLK last loaded, for the hold time of A to D.
    loaded_at: Option<Time>,
    /// When CLK last decided by ENP and ENT, for their hold time.
    enabled_at: Option<Time>,
}

impl Counter {
    /// Every input, each of whose changes the counter looks at.
    fn inputs(&self) -> impl Iterator<Item = In> + use<> {
        [self.clr, self.clk, self.load].into_iter().chain(self.enables).chain(self.data)
    }

    fn levels(&self) -> Levels {
        Levels {
            clr: self.clr.level(),
            clk: self.clk.level(),
            load: self.load.level(),
            enables: self.enables.map(In::level),
            data: self.data.map(In::level),
        }
    }

    /// Drive the outputs as they are from power-up: to what CLR says, or to
    /// levels nobody knows.
    fn power_up(&mut self) {
        self.count = match self.clr.bit() {
            Some(false) => [Some(false); 4],
            _ => [None; 4],
        };
        for (bit, pin) in self.q.iter_mut().enumerate() {
            pin.drive_after(drive(self.count[bit]), Time::ZERO);
        }
        self.rco.drive_after(ripple_carry(self.count, self.enables[1].bit()), Time::ZERO);
        self.before = self.levels();
    }

    /// Act on the inputs' changes at this instant.
    fn step(&mut self, cx: TaskCx) {
        let now = self.levels();
        self.check_pulses(cx);
        self.check_holds(cx, now);
        let before = std::mem::replace(&mut self.before, now);
        let was = self.count;
        if before.clr != now.clr {
            self.count = match self.clr.bit() {
                Some(false) => [Some(false); 4],
                Some(true) => self.count,
                None => [None; 4],
            };
        }
        // A clock edge counts only while CLR is high.
        let clocked = before.clk != Level::High && now.clk == Level::High && self.clr.is_high();
        if clocked {
            self.clock(cx);
        }
        self.drive_outputs(was, clocked, before.enables[1] != now.enables[1]);
    }

    /// Report the CLR and CLK pulses that just ended too short.
    fn check_pulses(&self, cx: TaskCx) {
        let (names, required) = (self.names, self.required);
        let clear = Some((names.clr_low, required.clear_pulse));
        check_pulse(cx, self.clr, self.before.clr, clear, None);
        let low = (names.clk_low, required.clock_low);
        let high = required.clock_high.map(|high| (names.clk_high, high));
        check_pulse(cx, self.clk, self.before.clk, Some(low), high);
    }

    /// Report the inputs that changed too soon after the edge they decided.
    fn check_holds(&self, cx: TaskCx, now: Levels) {
        let (names, required, before) = (self.names, self.required, self.before);
        let at = cx.now();
        let soon_after = |edge: Option<Time>, hold: Time| edge.is_some_and(|edge| at - edge < hold);
        if before.load != now.load && soon_after(self.clocked_at, required.load_after_clk) {
            cx.report(Finding::hold_time(self.load.net(), at, names.load_after_clk));
        }
        for ((input, [_, _, after]), (was, is)) in
            self.enables.iter().zip(names.enables).zip(before.enables.iter().zip(&now.enables))
        {
            if was != is && soon_after(self.enabled_at, required.enable_after_clk) {
                cx.report(Finding::hold_time(input.net(), at, after));
            }
        }
        for ((input, [_, _, after, _]), (was, is)) in
            self.data.iter().zip(names.data).zip(before.data.iter().zip(&now.data))
        {
            if was != is && soon_after(self.loaded_at, required.data_after_clk) {
                cx.report(Finding::hold_time(input.net(), at, after));
            }
        }
    }

    /// Take a clock edge while CLR is high: load A to D while LOAD is low,
    /// or else count if ENP and ENT are high. The inputs it decides by are
    /// checked for their set-up times.
    fn clock(&mut self, cx: TaskCx) {
        let (names, required) = (self.names, self.required);
        let at = cx.now();
        check_frequency(cx, self.clk, self.clocked_at, required.max_clock_hz, names.clk_frequency);
        let too_soon = |input: In, limit: Time| at - input.changed_at() < limit;
        if too_soon(self.clr, required.clr_before_clk) {
            cx.report(Finding::setup_time(self.clr.net(), at, names.clr_before_clk));
        }
        if too_soon(self.load, required.load_before_clk) {
            cx.report(Finding::setup_time(self.load.net(), at, names.load_before_clk));
        }
        self.clocked_at = Some(at);
        if self.load.is_high() {
            for (&input, [_, before_clk, _]) in self.enables.iter().zip(names.enables) {
                if too_soon(input, required.enable_before_clk) {
                    cx.report(Finding::setup_time(input.net(), at, before_clk));
                }
            }
            self.enabled_at = Some(at);
            if self.enables.map(In::is_high) == [true, true] {
                self.count = next(self.count);
            }
        } else {
            for (&input, [_, before_clk, ..]) in self.data.iter().zip(names.data) {
                if too_soon(input, required.data_before_clk) {
                    cx.report(Finding::setup_time(input.net(), at, before_clk));
                }
            }
            self.loaded_at = Some(at);
            self.count = self.data.map(take);
        }
    }

    /// Drive the Q outputs if the count changed from `was`, and RCO if the
    /// count or ENT changed, after the longest delay of what changed.
    fn drive_outputs(&mut self, was: Count, clocked: bool, ent_changed: bool) {
        let both = |time: Time| Delays { rise: time, fall: time };
        let timing = self.timing;
        let (clear_to_q, clear_to_rco) = (both(timing.clear_to_q), both(timing.clear_to_rco));
        let changed = self.count != was;
        if changed {
            let delays = if clocked { timing.clock_to_q } else { clear_to_q };
            for (bit, pin) in self.q.iter_mut().enumerate() {
                let level = drive(self.count[bit]);
                pin.drive_after(level, delays.to(level));
            }
        }
        let carry = ripple_carry(self.count, self.enables[1].bit());
        let causes = [
            (changed && clocked, timing.clock_to_rco),
            (changed && !clocked, clear_to_rco),
            (ent_changed, timing.ent_to_rco),
        ];
        let delay = causes
            .into_iter()
            .filter(|&(caused, _)| caused)
            .map(|(_, delays)| delays.to(carry))
            .max();
        if let Some(delay) = delay {
            self.rco.drive_after(carry, delay);
        }
    }
}
