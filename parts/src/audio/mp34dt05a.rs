//! The MP34DT05-A: a digital MEMS microphone with a PDM output.
//!
//! Written from ST's datasheet DS12239 rev 5. While CLK runs, the microphone
//! sends a bit in each period of it, and the density of the ones follows the
//! sound. L/R selects the half of the period in which it drives DOUT: with GND
//! that in which CLK is low, and with VDD that in which it is high (table 6).
//! In the other half DOUT is released, for a second microphone on the same
//! line. L/R has a pull-down in the chip.
//!
//! # The sound
//!
//! The test gives the sound pressure at the microphone as a [`Quantity`] in
//! pascals, which the microphone reads for each bit. A sine of 94 dBSPL, which
//! is 1 Pa RMS, gives one of -26 dBFS, the typical sensitivity of table 2. What
//! is beyond full scale is clipped. A microphone that needs a sound for which
//! the test has given none stops the run.
//!
//! The bits are those of a modulator of the second order without any noise of
//! its own. The datasheet does not say how the chip makes them. It does not say
//! either which sign the output has: here, a pressure above that of the air
//! around gives more ones.
//!
//! # The clock
//!
//! CLK with a period of 308 ns to 1000 ns is for normal operation, and one
//! slower than 0.23 MHz, or one that stands still, for the power-down mode
//! (table 4). Table 2 and table 4 have 1.2 MHz as the least frequency too,
//! whose period is 833 ns. The longer period is the one that is allowed here. A
//! clock in between, one that is too fast, or one whose duty cycle is not 40 %
//! to 60 %, is a finding. A single period in between is not, as it is where a
//! clock changes.
//!
//! The data is valid Ton after the first edge of the clock, 10 ms at most. The
//! datasheet does not say what DOUT has until then. Here it has ones and zeros
//! in turn, which are silence.

use std::f64::consts::FRAC_1_SQRT_2;

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId};
use microsim_core::sim::{Builder, Quantity, Sim, TaskCx, Time};
use microsim_core::units::Voltage;
use microsim_core::{ComponentFault, Finding};

use crate::description::{Column, Description, Supply};
use crate::output::{Loaded, Output, Voltages};

/// DOUT: table 2, at the 1.8 V that it is for.
const OUTPUT: Output =
    Output::new(&[Voltages::new(1_800, Loaded::limit(630, 1_000), Loaded::limit(1_170, 1_000))]);

/// The "200 kohm pull/down resistor" of L/R (section 8.1).
const PULL: Electrical = Electrical { pull_down: 200_000.0, ..Electrical::PLACEHOLDER };

/// TCLK at its shortest and its longest, for the normal mode (table 4).
const SHORTEST: Time = Time::from_ns(308);
const LONGEST: Time = Time::from_ns(1_000);
/// The period of fPD, 0.23 MHz: a longer one is for the power-down mode.
const POWER_DOWN: Time = Time::from_ps(4_347_826);

/// What part of full scale 1 Pa is: -26 dBFS for a sine of 1 Pa RMS, which has
/// a peak of 1.414 Pa.
const SENSITIVITY: f64 = 0.050_118_723_362_727_22 * FRAC_1_SQRT_2;

/// The nets of the microphone.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// L/R, which selects the half of CLK.
    pub lr: NetId,
    pub clk: NetId,
    pub dout: NetId,
}

/// The microphone's timing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Ton, from the first edge of CLK to valid data.
    pub turn_on: Time,
    /// Tdv, from an edge of CLK to the bit.
    ///
    /// DOUT is released until then. The datasheet has it driven from Ten on, to
    /// a level that is not valid yet.
    pub valid: Time,
    /// Tdis, from the other edge of CLK until DOUT is released.
    pub disable: Time,
}

impl Timing {
    /// The longest times of tables 2 and 4.
    pub const LONGEST: Timing = Timing {
        turn_on: Time::from_ms(10),
        valid: Time::from_ns(105),
        disable: Time::from_ns(10),
    };
}

/// An MP34DT05-A on the board, for a test to give it a sound.
#[derive(Clone, Debug)]
pub struct Mp34dt05a {
    sound: Quantity<f64>,
}

impl Mp34dt05a {
    /// The sound pressure at the microphone in pascals, to set it for later
    /// times.
    pub fn sound(&self) -> &Quantity<f64> {
        &self.sound
    }

    /// Play `samples` in pascals at the microphone, `rate` of them a second,
    /// from now on.
    ///
    /// The last one stays.
    pub fn play(&self, sim: &mut Sim, rate: u32, samples: &[f64]) {
        let start = sim.now() + Time::from_ps(1);
        for (index, &pascals) in (0..).zip(samples) {
            let span = Time::from_ps(index * 1_000_000_000_000 / u64::from(rate));
            self.sound.set(sim, start + span, pascals);
        }
    }
}

/// ST's MP34DT05-A, with the pins of table 1 and the supply of table 2.
pub static MP34DT05A: Description = Description {
    names: &[("MP34DT05-A", "HCLGA-4"), ("MP34DT05TR-A", "HCLGA-4")],
    pins: &["VDD", "LR", "CLK", "DOUT", "GND"],
    supply: Some(Supply { vcc: "VDD", ..Supply::vcc_to_gnd(1_600, 1_800, 3_600) }),
    outputs: &[&OUTPUT],
    contents: None,
    documents: &[Document::new(
        "DS12239",
        "5",
        "MP34DT05-A MEMS digital microphone with PDM output, datasheet",
        "https://www.st.com/resource/en/datasheet/mp34dt05-a.pdf",
    )],
    symbols: &[
        ("Ton", "Turn-on time, from the first edge of CLK to valid data"),
        ("Tdv", "Delay from an edge of CLK to valid data"),
        ("Tdis", "Delay from the other edge of CLK to DOUT released"),
    ],
    columns: &[Column {
        from: Voltage::from_mv(1_600),
        parameters: Table {
            rows: &[
                Row::at_most("Ton", Timing::LONGEST.turn_on),
                Row::at_most("Tdv", Timing::LONGEST.valid),
                Row::at_most("Tdis", Timing::LONGEST.disable),
            ],
        },
        add: |sim, pin, parameters, _| {
            let pins = Pins { lr: pin("LR"), clk: pin("CLK"), dout: pin("DOUT") };
            let sound = Quantity::unset(sim);
            Some(Handle::new(add(sim, pins, timing_of(parameters, sim), sound)))
        },
    }],
};

fn timing_of(parameters: &Parameters, sim: &Builder) -> Timing {
    Timing {
        turn_on: parameters.time("Ton", sim),
        valid: parameters.time("Tdv", sim),
        disable: parameters.time("Tdis", sim),
    }
}

/// Put an MP34DT05-A on the board, which hears `sound`, in pascals.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing, sound: Quantity<f64>) -> Mp34dt05a {
    let microphone = Microphone {
        lr: In::new(sim, pins.lr).named("L/R"),
        clk: In::new(sim, pins.clk).named("CLK"),
        dout: Out::delayed(sim, pins.dout, timing.valid, OUTPUT.of(sim)).push_pull(sim, "DOUT"),
        pull: sim.driver_add(pins.lr, PULL),
        timing,
        sound: sound.clone(),
        clock: Clock::default(),
        modulator: Modulator::default(),
    };
    sim.powered_spawn(move |cx| {
        let mut microphone = microphone.clone();
        async move {
            cx.drive(microphone.pull, Drive::PullDown);
            let mut was = microphone.clk.bit();
            loop {
                microphone.clk.changed().await;
                // A clock that changes may be at no plain level for a while.
                let Some(high) = microphone.clk.bit() else { continue };
                if was.replace(high).is_some_and(|was| was != high) {
                    microphone.edge(cx, high);
                }
            }
        }
    });
    Mp34dt05a { sound }
}

/// What the microphone has seen of CLK.
#[derive(Clone, Copy, Debug, Default)]
struct Clock {
    /// The last edge, and the one before it, which went the other way.
    edges: [Option<Time>; 2],
    /// The first edge of the clock, if it runs.
    started: Option<Time>,
    /// The edges in a row that end a period for neither mode.
    between: u32,
}

/// A modulator of the second order: it feeds its last two errors back.
#[derive(Clone, Copy, Debug, Default)]
struct Modulator {
    errors: [f64; 2],
}

impl Modulator {
    /// The next bit for `input`, a part of full scale.
    fn bit(&mut self, input: f64) -> bool {
        let [last, older] = self.errors;
        let value = input.clamp(-1.0, 1.0) + 2.0 * last - older;
        let is_high = value >= 0.0;
        // Near full scale, the errors would grow without a limit.
        let error = (value - if is_high { 1.0 } else { -1.0 }).clamp(-2.0, 2.0);
        self.errors = [error, last];
        is_high
    }
}

#[derive(Clone)]
struct Microphone {
    lr: In,
    clk: In,
    dout: Out,
    pull: DriverId,
    timing: Timing,
    sound: Quantity<f64>,
    clock: Clock,
    modulator: Modulator,
}

impl Microphone {
    /// Act on an edge of CLK, after which it is `high`.
    fn edge(&mut self, cx: TaskCx, high: bool) {
        self.clock_check(cx);
        if self.lr.is_high() != high {
            self.dout.drive_after(Drive::HighZ, self.timing.disable);
            return;
        }
        let now = cx.now();
        let is_valid = self.clock.started.is_some_and(|at| now >= at + self.timing.turn_on);
        let sound = if is_valid { self.sound.at(now) } else { Some(0.0) };
        let Some(pascals) = sound else {
            let what = "the sound at an MP34DT05-A for which the test has set none";
            cx.fault(ComponentFault::Undefined { what });
            return;
        };
        self.dout.set(self.modulator.bit(pascals * SENSITIVITY));
    }

    /// Follow the clock at an edge, and report what is wrong with it.
    fn clock_check(&mut self, cx: TaskCx) {
        let now = cx.now();
        let [last, before] = self.clock.edges;
        self.clock.edges = [Some(now), last];
        let period = before.map(|before| now - before);
        let (Some(last), Some(period)) = (last, period) else { return };
        if period > POWER_DOWN {
            self.clock = Clock { edges: self.clock.edges, ..Clock::default() };
            self.modulator = Modulator::default();
            return;
        }
        self.clock.started = self.clock.started.or(before);
        let is_between = period > LONGEST;
        self.clock.between = if is_between { self.clock.between + 1 } else { 0 };
        // One period that is too long is in those of three edges.
        if period < SHORTEST || self.clock.between > 3 {
            let by = "TCLK, 308 ns to 1000 ns, or more than 4348 ns to power down";
            cx.report(Finding::clock_frequency(self.clk.net(), now, by));
        }
        let (half, whole) = ((now - last).as_ps(), period.as_ps());
        if !is_between && !(4 * whole..=6 * whole).contains(&(10 * half)) {
            let by = "the duty cycle of CLK, 40 % to 60 %";
            cx.report(Finding::pulse_duration(self.clk.net(), now, by));
        }
    }
}

#[cfg(test)]
mod tests;
