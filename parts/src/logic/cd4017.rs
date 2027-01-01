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
//! model has each. The maximum clock frequency is checked too, as at 10 V
//! and 15 V two minimum clock pulses would make a faster one.

use microsim_core::Finding;
use microsim_core::param::{Limits, Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::check::{frequency_check, pulse_check};
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};
use microsim_core::units::Voltage;

use crate::description::{Column, Description, Supply};
use crate::output::{Loaded, Output, Voltages};

/// The outputs, from the datasheet's static electrical characteristics: the
/// least current at 125 °C, and the typical one at 25 °C.
///
/// The datasheet limits the power in an output's transistor, to 100 mW, and not
/// its current.
const OUTPUT: Output = Output::new(&[
    Voltages::new(5_000, Loaded::currents(400, 1_000, 360), Loaded::currents(4_600, 1_000, 360)),
    Voltages::new(10_000, Loaded::currents(500, 2_600, 900), Loaded::currents(9_500, 2_600, 900)),
    Voltages::new(
        15_000,
        Loaded::currents(1_500, 6_800, 2_400),
        Loaded::currents(13_500, 6_800, 2_400),
    ),
]);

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

/// Maximum clock frequency, and minimum pulse widths, set-up and removal times,
/// from the recommended operating conditions on the datasheet's page 3-51.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// fCL, the clock frequency, at most.
    pub max_clock_hz: u64,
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
        max_clock_hz: 2_500_000,
        clock_pulse: Time::from_ns(200),
        inhibit_before_clock: Time::from_ns(230),
        reset_pulse: Time::from_ns(260),
        reset_removal: Time::from_ns(400),
    };

    /// The minimum at VDD = 10 V.
    pub const AT_10V: Requirements = Requirements {
        max_clock_hz: 5_000_000,
        clock_pulse: Time::from_ns(90),
        inhibit_before_clock: Time::from_ns(100),
        reset_pulse: Time::from_ns(110),
        reset_removal: Time::from_ns(280),
    };

    /// The minimum at VDD = 15 V.
    pub const AT_15V: Requirements = Requirements {
        max_clock_hz: 5_500_000,
        clock_pulse: Time::from_ns(60),
        inhibit_before_clock: Time::from_ns(70),
        reset_pulse: Time::from_ns(60),
        reset_removal: Time::from_ns(150),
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

    /// Typical, at VDD = 10 V, 25 °C and a 50 pF load.
    pub const TYPICAL_10V: Timing = Timing {
        clock_to_output: Time::from_ns(135),
        clock_to_carry: Time::from_ns(125),
        reset_to_output: Time::from_ns(115),
        requirements: Requirements::AT_10V,
    };

    /// The maximum at VDD = 10 V, 25 °C and a 50 pF load.
    pub const MAX_10V: Timing = Timing {
        clock_to_output: Time::from_ns(270),
        clock_to_carry: Time::from_ns(250),
        reset_to_output: Time::from_ns(230),
        requirements: Requirements::AT_10V,
    };

    /// Typical, at VDD = 15 V, 25 °C and a 50 pF load.
    pub const TYPICAL_15V: Timing = Timing {
        clock_to_output: Time::from_ns(85),
        clock_to_carry: Time::from_ns(80),
        reset_to_output: Time::from_ns(85),
        requirements: Requirements::AT_15V,
    };

    /// The maximum at VDD = 15 V, 25 °C and a 50 pF load.
    pub const MAX_15V: Timing = Timing {
        clock_to_output: Time::from_ns(170),
        clock_to_carry: Time::from_ns(160),
        reset_to_output: Time::from_ns(170),
        requirements: Requirements::AT_15V,
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, requirements: Requirements, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            clock_to_output: time("tPHL,tPLH(CLOCK-Q)"),
            clock_to_carry: time("tPHL,tPLH(CLOCK-CARRY OUT)"),
            reset_to_output: time("tPHL,tPLH(RESET-Q,CARRY OUT)"),
            requirements,
        }
    }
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
    let through = OUTPUT.of(sim);
    let mut names = OUTPUTS.into_iter();
    let decoded = pins.outputs.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, timing.clock_to_output, &through).push_pull(sim, name)
    });
    let chip = Cd4017 {
        clock: In::new(sim, pins.clock).named("CD4017B CLOCK"),
        inhibit: In::new(sim, pins.clock_inhibit).named("CD4017B CLOCK INHIBIT"),
        reset: In::new(sim, pins.reset).named("CD4017B RESET"),
        decoded,
        carry: Out::delayed(sim, pins.carry_out, timing.clock_to_carry, &through)
            .push_pull(sim, "CD4017B CARRY OUT"),
        timing,
        count: None,
        before: [Level::Unknown; 3],
        clocked_at: None,
    };
    sim.powered_spawn(move |cx| {
        let mut chip = chip.clone();
        async move {
            chip.power_up();
            loop {
                first(chip.inputs().map(In::changed)).await;
                chip.step(cx);
            }
        }
    });
}

/// A CD4017B on the board: its pins, its count and what its task has seen
/// of its inputs.
#[derive(Clone)]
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
    /// When CLOCK last rose, for the clock frequency.
    clocked_at: Option<Time>,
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
        self.pulses_check(cx);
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
    fn pulses_check(&self, cx: TaskCx) {
        let [clock_was, _, reset_was] = self.before;
        let required = self.timing.requirements;
        let clock_pulse = required.clock_pulse;
        pulse_check(
            cx,
            self.clock,
            clock_was,
            Some(("CD4017B CLOCK low", clock_pulse)),
            Some(("CD4017B CLOCK high", clock_pulse)),
        );
        pulse_check(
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
    fn clock_edge(&mut self, cx: TaskCx, clock_was: Level, inhibit_was: Level) -> Option<bool> {
        let clock_is = self.clock.level();
        let clock_rose = clock_was != Level::High && clock_is == Level::High;
        let inhibit_fell = inhibit_was == Level::High
            && self.inhibit.level() == Level::Low
            && clock_is == Level::High;
        match (clock_rose, inhibit_fell) {
            (true, _) => {
                let at = cx.now();
                let max_hz = self.timing.requirements.max_clock_hz;
                let by = "CD4017B CLOCK frequency";
                frequency_check(cx, self.clock, self.clocked_at.replace(at), max_hz, by);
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

/// The CD4017B's delays, typical and at most, at VDD = 5 V, 25 °C and 50 pF.
pub const AT_5V: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_5V;
    Table {
        rows: &[
            Row::delay("tPHL,tPLH(CLOCK-Q)", TYPICAL.clock_to_output, MAX.clock_to_output),
            Row::delay("tPHL,tPLH(CLOCK-CARRY OUT)", TYPICAL.clock_to_carry, MAX.clock_to_carry),
            Row::delay(
                "tPHL,tPLH(RESET-Q,CARRY OUT)",
                TYPICAL.reset_to_output,
                MAX.reset_to_output,
            ),
        ],
    }
};

/// The CD4017B's delays, typical and at most, at VDD = 10 V, 25 °C and 50 pF.
pub const AT_10V: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_10V;
    const MAX: Timing = Timing::MAX_10V;
    Table {
        rows: &[
            Row::delay("tPHL,tPLH(CLOCK-Q)", TYPICAL.clock_to_output, MAX.clock_to_output),
            Row::delay("tPHL,tPLH(CLOCK-CARRY OUT)", TYPICAL.clock_to_carry, MAX.clock_to_carry),
            Row::delay(
                "tPHL,tPLH(RESET-Q,CARRY OUT)",
                TYPICAL.reset_to_output,
                MAX.reset_to_output,
            ),
        ],
    }
};

/// The CD4017B's delays, typical and at most, at VDD = 15 V, 25 °C and 50 pF.
pub const AT_15V: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_15V;
    const MAX: Timing = Timing::MAX_15V;
    Table {
        rows: &[
            Row::delay("tPHL,tPLH(CLOCK-Q)", TYPICAL.clock_to_output, MAX.clock_to_output),
            Row::delay("tPHL,tPLH(CLOCK-CARRY OUT)", TYPICAL.clock_to_carry, MAX.clock_to_carry),
            Row::delay(
                "tPHL,tPLH(RESET-Q,CARRY OUT)",
                TYPICAL.reset_to_output,
                MAX.reset_to_output,
            ),
        ],
    }
};

/// The supply that page 3-51 recommends.
const SUPPLY: Supply = Supply {
    vcc: "VDD",
    gnd: "VSS",
    range: Limits {
        minimum: Some(Voltage::from_volts(3)),
        typical: None,
        maximum: Some(Voltage::from_volts(18)),
    },
    io: None,
    backup: None,
};

/// TI's CD4017B, from pages 3-51 and 3-54 of its datasheet.
///
/// The pins Q0 to Q9 are its decoded outputs 0 to 9. It runs from 3 V, but the
/// datasheet has no timing below 5 V, so a lower supply stops the run.
pub static CD4017B: Description = Description {
    names: &[
        ("CD4017BE", "N16"),
        ("CD4017BM", "D16"),
        ("CD4017BNS", "NS16"),
        ("CD4017BPW", "PW16"),
    ],
    pins: &[
        "Q5",
        "Q1",
        "Q0",
        "Q2",
        "Q6",
        "Q7",
        "Q3",
        "VSS",
        "Q8",
        "Q4",
        "Q9",
        "CARRY OUT",
        "CLOCK INHIBIT",
        "CLOCK",
        "RESET",
        "VDD",
    ],
    supply: Some(SUPPLY),
    outputs: &[&OUTPUT],
    contents: None,
    documents: &[Document::new(
        "SCHS027",
        "C",
        "CD4017B, CD4022B CMOS counter/dividers, datasheet",
        "https://www.ti.com/lit/ds/symlink/cd4017b.pdf",
    )],
    symbols: &[
        ("tPHL,tPLH(CLOCK-Q)", "Delay from CLOCK to a decoded output"),
        ("tPHL,tPLH(CLOCK-CARRY OUT)", "Delay from CLOCK to CARRY OUT"),
        ("tPHL,tPLH(RESET-Q,CARRY OUT)", "Delay from RESET to a decoded output or CARRY OUT"),
    ],
    columns: &[
        Column {
            from: Voltage::from_volts(5),
            parameters: AT_5V,
            add: |sim, pin, parameters, _| {
                add(sim, pinout(pin), Timing::of(parameters, Requirements::AT_5V, sim));
                None
            },
        },
        Column {
            from: Voltage::from_volts(10),
            parameters: AT_10V,
            add: |sim, pin, parameters, _| {
                add(sim, pinout(pin), Timing::of(parameters, Requirements::AT_10V, sim));
                None
            },
        },
        Column {
            from: Voltage::from_volts(15),
            parameters: AT_15V,
            add: |sim, pin, parameters, _| {
                add(sim, pinout(pin), Timing::of(parameters, Requirements::AT_15V, sim));
                None
            },
        },
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`CD4017B`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        clock: pin("CLOCK"),
        clock_inhibit: pin("CLOCK INHIBIT"),
        reset: pin("RESET"),
        outputs: ["Q0", "Q1", "Q2", "Q3", "Q4", "Q5", "Q6", "Q7", "Q8", "Q9"].map(pin),
        carry_out: pin("CARRY OUT"),
    }
}

#[cfg(test)]
mod tests;
