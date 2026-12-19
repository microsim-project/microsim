//! The CD4017B: a decade counter with ten decoded outputs.
//!
//! Written from Texas Instruments' CD4017B datasheet, SCHS027 rev C, a
//! scan of Harris Semiconductor's. Its pages are numbered 3-51 to 3-55.
//! Other makers' parts behave the same, with their own timing.
//!
//! The counter advances one count on a rising CLOCK while CLOCK INHIBIT is
//! low, and holds while CLOCK INHIBIT is high (page 3-51). The two are
//! gated together, so a falling CLOCK INHIBIT while CLOCK is high advances
//! it too: the note on page 3-51 counts on that, to clock it on the falling
//! edge of a clock on CLOCK INHIBIT. A high RESET clears it to zero, at
//! once. The decoded output of the count is high, the others low. CARRY OUT
//! is high for counts 0 to 4 and low for 5 to 9 (figure 2), so it rises
//! every ten clocks, to clock the next counter in a chain.
//!
//! The inputs are checked against the minimum pulse widths, the set-up
//! time of CLOCK INHIBIT and the removal time of RESET of the recommended
//! operating conditions (page 3-51). What misses them is reported as a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration) or
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) finding. The model
//! still acts on such an input as if it had been met.
//!
//! The datasheet does not say what the counter holds after power-up, only
//! that its anti-lock gating assures the proper sequence. The model does
//! not know either: until it is reset, every output is driven to a level
//! nobody knows. So is every output while RESET floats or is at a level
//! nobody knows. At a clock edge, a CLOCK INHIBIT or RESET that floats is
//! a finding.
//!
//! The datasheet gives timing at VDD = 5, 10 and 15 V and 25 °C. The
//! model has that at 5 V.

use microsim_core::Finding;
use microsim_core::sim::net::{Drive, Level, NetId, Resistances};
use microsim_core::sim::{Builder, TaskCx, Time, first};

use microsim_logic::check::check_pulse;
use microsim_logic::{In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets the chip's pins are on, by the names of the datasheet's
/// terminal diagram.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub clock: NetId,
    pub clock_inhibit: NetId,
    pub reset: NetId,
    /// The decoded outputs, 0 to 9.
    pub outputs: [NetId; 10],
    pub carry_out: NetId,
}

/// Propagation delays, from the datasheet's dynamic electrical
/// characteristics on page 3-54, and what the chip asks of its inputs, from
/// the recommended operating conditions on page 3-51.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPHL and tPLH, from CLOCK to a decoded output.
    pub clock_to_output: Time,
    /// tPHL and tPLH, from CLOCK to CARRY OUT.
    pub clock_to_carry: Time,
    /// tPHL and tPLH, from RESET to CARRY OUT or a decoded output.
    pub reset_to_output: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// Minimum pulse widths, set-up and removal times, from the recommended
/// operating conditions on the datasheet's page 3-51.
///
/// The maximum clock frequency is not checked on its own: at 5 V it is
/// 2.5 MHz, the one that two minimum clock pulses of 200 ns make, and
/// those are checked.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// tW, CLOCK high or low.
    pub clock_pulse: Time,
    /// tS, CLOCK INHIBIT before CLOCK↑.
    pub inhibit_before_clock: Time,
    /// tW, RESET high.
    pub reset_pulse: Time,
    /// tREM, RESET low before CLOCK↑.
    pub reset_removal: Time,
}

impl Requirements {
    /// The minimum at VDD = 5 V.
    pub const AT_5V: Requirements = Requirements {
        clock_pulse: Time::from_ns(200),
        inhibit_before_clock: Time::from_ns(230),
        reset_pulse: Time::from_ns(260),
        reset_removal: Time::from_ns(400),
    };
}

impl Timing {
    /// Typical, at VDD = 5 V, 25 °C and a 50 pF load.
    pub const TYPICAL_5V: Timing = Timing {
        clock_to_output: Time::from_ns(325),
        clock_to_carry: Time::from_ns(300),
        reset_to_output: Time::from_ns(265),
        requirements: Requirements::AT_5V,
    };

    /// The maximum at VDD = 5 V, 25 °C and a 50 pF load.
    pub const MAX_5V: Timing = Timing {
        clock_to_output: Time::from_ns(650),
        clock_to_carry: Time::from_ns(600),
        reset_to_output: Time::from_ns(530),
        requirements: Requirements::AT_5V,
    };
}

/// How the decoded outputs and CARRY OUT are driven at `count`, if anyone
/// knows it.
fn outputs(count: Option<u8>) -> ([Drive; 10], Drive) {
    let level = |high| if high { Drive::High } else { Drive::Low };
    match count {
        None => ([Drive::Unknown; 10], Drive::Unknown),
        Some(count) => {
            (std::array::from_fn(|output| level(output == usize::from(count))), level(count < 5))
        }
    }
}

/// What contention findings name the decoded outputs by.
const OUTPUTS: [&str; 10] = [
    "CD4017B 0",
    "CD4017B 1",
    "CD4017B 2",
    "CD4017B 3",
    "CD4017B 4",
    "CD4017B 5",
    "CD4017B 6",
    "CD4017B 7",
    "CD4017B 8",
    "CD4017B 9",
];

/// Put a CD4017B on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let mut names = OUTPUTS.into_iter();
    let decoded = pins.outputs.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, timing.clock_to_output, RESISTANCES).push_pull(sim, name)
    });
    let mut chip = Cd4017 {
        clock: In::new(sim, pins.clock).named("CD4017B CLOCK"),
        inhibit: In::new(sim, pins.clock_inhibit).named("CD4017B CLOCK INHIBIT"),
        reset: In::new(sim, pins.reset).named("CD4017B RESET"),
        decoded,
        carry: Out::delayed(sim, pins.carry_out, timing.clock_to_carry, RESISTANCES)
            .push_pull(sim, "CD4017B CARRY OUT"),
        timing,
        count: None,
        before: [Level::Unknown; 3],
    };
    sim.spawn(move |cx| async move {
        chip.power_up();
        loop {
            first(chip.inputs().map(In::changed)).await;
            chip.step(cx);
        }
    });
}

/// A CD4017B on the board: its pins, its count and what its task has seen
/// of its inputs.
struct Cd4017 {
    clock: In,
    inhibit: In,
    reset: In,
    decoded: [Out; 10],
    carry: Out,
    timing: Timing,
    /// The count, if anyone knows it.
    count: Option<u8>,
    /// The levels of [`Cd4017::inputs`] before this instant's changes.
    before: [Level; 3],
}

impl Cd4017 {
    /// The inputs: CLOCK, CLOCK INHIBIT and RESET.
    fn inputs(&self) -> [In; 3] {
        [self.clock, self.inhibit, self.reset]
    }

    /// Drive the outputs as they are from power-up: to levels nobody knows,
    /// unless RESET is high.
    fn power_up(&mut self) {
        self.before = self.inputs().map(In::level);
        self.count = (self.reset.level() == Level::High).then_some(0);
        self.drive(Time::ZERO, Time::ZERO);
    }

    /// Act on the inputs' changes at this instant.
    fn step(&mut self, cx: TaskCx) {
        self.check_pulses(cx);
        let [clock_was, inhibit_was, reset_was] = self.before;
        self.before = self.inputs().map(In::level);
        let held = self.count;
        match self.reset.level() {
            Level::High => self.count = Some(0),
            Level::Low => {}
            _ => self.count = None,
        }
        let advances = self.clock_edge(cx, clock_was, inhibit_was);
        self.advance(cx, advances);
        if self.count != held {
            let timing = self.timing;
            match reset_was != self.reset.level() {
                true => self.drive(timing.reset_to_output, timing.reset_to_output),
                false => self.drive(timing.clock_to_output, timing.clock_to_carry),
            }
        }
    }

    /// Report the clock and reset pulses that just ended too short.
    fn check_pulses(&self, cx: TaskCx) {
        let [clock_was, _, reset_was] = self.before;
        let required = self.timing.requirements;
        let clock_pulse = required.clock_pulse;
        check_pulse(
            cx,
            self.clock,
            clock_was,
            Some(("CD4017B CLOCK low", clock_pulse)),
            Some(("CD4017B CLOCK high", clock_pulse)),
        );
        check_pulse(
            cx,
            self.reset,
            reset_was,
            None,
            Some(("CD4017B RESET high", required.reset_pulse)),
        );
    }

    /// Whether this instant is a clock edge that advances the count, if
    /// anyone knows: `Some(false)` if it is no edge.
    ///
    /// CLOCK rises, or CLOCK INHIBIT falls while CLOCK is high. Whether a
    /// rising CLOCK counts depends on CLOCK INHIBIT, which is a finding if
    /// it is not a plain 0 or 1.
    fn clock_edge(&self, cx: TaskCx, clock_was: Level, inhibit_was: Level) -> Option<bool> {
        let clock_is = self.clock.level();
        let clock_rose = clock_was != Level::High && clock_is == Level::High;
        let inhibit_fell = inhibit_was == Level::High
            && self.inhibit.level() == Level::Low
            && clock_is == Level::High;
        match (clock_rose, inhibit_fell) {
            (true, _) => {
                let at = cx.now();
                let required = self.timing.requirements.inhibit_before_clock;
                if at - self.inhibit.changed_at() < required {
                    let by = "CD4017B CLOCK INHIBIT before CLOCK↑";
                    cx.report(Finding::setup_time(self.inhibit.net(), at, by));
                }
                self.inhibit.sample().map(|inhibited| !inhibited)
            }
            (false, true) => Some(true),
            (false, false) => Some(false),
        }
    }

    /// Advance the count on a clock edge, unless RESET holds it at zero.
    fn advance(&mut self, cx: TaskCx, advances: Option<bool>) {
        if advances == Some(false) {
            return;
        }
        match (advances, self.reset.sample()) {
            (_, Some(true)) => {}
            (Some(true), Some(false)) => {
                let at = cx.now();
                if at - self.reset.changed_at() < self.timing.requirements.reset_removal {
                    let by = "CD4017B RESET removal before CLOCK↑";
                    cx.report(Finding::setup_time(self.reset.net(), at, by));
                }
                self.count = self.count.map(|count| (count + 1) % 10);
            }
            _ => self.count = None,
        }
    }

    /// Drive the outputs to show the count, the decoded ones after
    /// `to_output` and CARRY OUT after `to_carry`.
    fn drive(&mut self, to_output: Time, to_carry: Time) {
        let (decodes, carries) = outputs(self.count);
        for (output, drive) in self.decoded.iter_mut().zip(decodes) {
            output.drive_after(drive, to_output);
        }
        self.carry.drive_after(carries, to_carry);
    }
}

#[cfg(test)]
mod tests;
