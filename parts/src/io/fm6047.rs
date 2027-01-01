//! The FM6047: a driver of 16 LEDs with a constant current each, for the
//! columns of an LED display.
//!
//! Written from Fuman's FM6047 datasheet, S&CIC1879 version 1.0, which is in
//! Chinese. It names the pins of the serial data SDI and SDO in most places,
//! and SIN and SOUT in a few.
//!
//! A shift register takes SDI at the rising edges of CLK, OUT0 first and on
//! towards OUT15, and SDO shows its last bit, for the next driver in the chain.
//! LE passes it on to a latch, and the falling edge of OE from there to the
//! output register. So the next data can be shifted in and latched while the
//! outputs show the last (pages 1 to 3). While OE is low, each output whose bit
//! is 1 sinks its current. The others, and all of them while OE is high, are
//! off.
//!
//! # Commands
//!
//! The rising edges of CLK while LE is high say what LE's falling edge does
//! (page 4):
//!
//! | Edges | Command         | Here                                         |
//! |-------|-----------------|----------------------------------------------|
//! | 0, 1  |                 | latches the data                             |
//! | 2     | RESET_OEN       | stops the run                                |
//! | 3     | DATA_LATCH      | latches the data                             |
//! | 5     | OpenState LATCH | stops the run                                |
//! | 10    | WR_REG3         | stops the run                                |
//! | 11    | WR_REG1         | takes [`REGISTER_1`], and stops at any other |
//! | 12    | WR_REG2         | stops the run                                |
//!
//! Any other number stops the run too. Page 4 does not list a pulse with no
//! edge or with one, but the timing diagram on page 11 latches with none, and
//! the truth table on page 6 with one.
//!
//! The datasheet has three configuration registers and does not say what is in
//! them. [`REGISTER_1`] is what the firmware of Pimoroni's Galactic Unicorn
//! writes, whose LEDs then work as described here. One of the registers turns
//! on the sampling of SDI at both edges of CLK, which has no model.
//!
//! # Outputs
//!
//! An output that is on goes to GND through the resistance of its lowest
//! voltage, 0.25 V at 20 mA (page 1). The current that REXT sets is not
//! modelled, and neither is REXT. So where a load would pull more than that
//! current, the voltage of the output is lower than on hardware.
//!
//! The datasheet does not say what the registers hold after power-up. Until
//! data is latched, the outputs that are on are driven to a level nobody knows.
//!
//! LE has a pull-down and OE a pull-up in the chip (page 8).
//!
//! # Timing
//!
//! What misses the minimum pulse durations, set-up times and hold times is a
//! finding, and the model still acts on it as if it had been met. The datasheet
//! gives the times at 5 V or for 4.5 V to 5.5 V only. They stand for lower
//! supplies too, down to its 3.3 V. The current sinks turn on and off without a
//! slope.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::check::pulse_check;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Builder, TaskCx, Time, first};
use microsim_core::units::Voltage;
use microsim_core::{ComponentFault, Finding};

use crate::bits;
use crate::description::{Column, Description, Supply};
use crate::output::{Loaded, Output, Voltages};

/// What configuration register 1 is taken to be written with: the only value
/// with which the chip is known to work as the model does.
///
/// `init` of Pimoroni's `galactic_unicorn.cpp` writes it, and so does the crate
/// `galactic-unicorn-embassy`. The bit that is shifted in first is the most
/// significant.
pub const REGISTER_1: u16 = 0b1111_1111_1100_1110;

/// OUT0 to OUT15: page 1 for the voltage, and page 6 for the maximum current.
const SINK: Output = Output::new(&[Voltages::low(3_300, Loaded::limit(250, 20_000))]).at_most(45);

/// SDO, from page 8, which gives it for 4.5 V to 5.5 V.
const SERIAL: Output =
    Output::new(&[Voltages::new(5_000, Loaded::limit(400, 1_000), Loaded::limit(4_600, 1_000))]);

/// The pull-down of LE and the pull-up of OE, typical on page 8.
const PULL: Electrical =
    Electrical { pull_down: 300_000.0, pull_up: 300_000.0, ..Electrical::PLACEHOLDER };

/// The nets the chip's pins are on, by their names on page 2. OE and the
/// outputs are active low.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    pub sdi: NetId,
    pub clk: NetId,
    pub le: NetId,
    pub oe: NetId,
    /// OUT0 to OUT15.
    pub out: [NetId; 16],
    pub sdo: NetId,
}

/// Propagation delays, and what the chip asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpLH3 and tpHL3, OE to an output.
    pub oe_to_out: Time,
    /// tpHL2, CLK to SDO.
    pub clk_to_sdo: Time,
    pub requirements: Requirements,
}

/// Minimum pulse durations, set-up times and hold times, from pages 5 and 7.
///
/// Where the pages differ, it is the longer: page 5 has 3 ns for SDI, and page
/// 7 has 5 ns for LE after CLK. The clock pulses keep CLK to the 25 MHz of
/// page 6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// twCLK, CLK high or low.
    pub clk_pulse: Time,
    /// twLE, LE high.
    pub le_pulse: Time,
    /// TSW_LE, LE low.
    pub le_low: Time,
    /// twOE, OE high or low.
    pub oe_pulse: Time,
    /// tSETUP1, SDI before CLK↑.
    pub sdi_before_clk: Time,
    /// tHOLD1, SDI after CLK↑.
    pub sdi_after_clk: Time,
    /// TSU_LE, LE↑ before CLK↑.
    pub le_high_before_clk: Time,
    /// tSETUP2, LE↓ before CLK↑.
    pub le_low_before_clk: Time,
    /// THD_LE, LE↓ after CLK↑.
    pub le_after_clk: Time,
}

impl Requirements {
    /// The minima of the datasheet.
    pub const MIN: Requirements = Requirements {
        clk_pulse: Time::from_ns(20),
        le_pulse: Time::from_ns(20),
        le_low: Time::from_ns(10),
        oe_pulse: Time::from_ns(40),
        sdi_before_clk: Time::from_ns(5),
        sdi_after_clk: Time::from_ns(5),
        le_high_before_clk: Time::from_ns(7),
        le_low_before_clk: Time::from_ns(5),
        le_after_clk: Time::from_ns(7),
    };
}

impl Timing {
    /// Typical, at 5 V and 25 °C (page 7).
    pub const TYPICAL: Timing = Timing {
        oe_to_out: Time::from_ns(28),
        clk_to_sdo: Time::from_ns(22),
        requirements: Requirements::MIN,
    };

    /// The maximum, at 5 V and 25 °C (page 7).
    pub const MAX: Timing = Timing {
        oe_to_out: Time::from_ns(31),
        clk_to_sdo: Time::from_ns(30),
        requirements: Requirements::MIN,
    };

    /// The delays of one part, whose `parameters` are of [`PARAMETERS`], for
    /// the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        Timing {
            oe_to_out: parameters.time("tpd(OE-OUT)", sim),
            clk_to_sdo: parameters.time("tpd(CLK-SDO)", sim),
            requirements: Requirements::MIN,
        }
    }
}

/// The delays of page 7.
pub const PARAMETERS: Table = {
    const TYPICAL: Timing = Timing::TYPICAL;
    const MAX: Timing = Timing::MAX;
    Table {
        rows: &[
            Row::delay("tpd(OE-OUT)", TYPICAL.oe_to_out, MAX.oe_to_out),
            Row::delay("tpd(CLK-SDO)", TYPICAL.clk_to_sdo, MAX.clk_to_sdo),
        ],
    }
};

/// Fuman's FM6047. Its pins are those of page 2, and its supply that of page 7.
pub static FM6047: Description = Description {
    names: &[("FM6047", "SSOP24")],
    pins: &[
        "GND", "SDI", "CLK", "LE", "OUT0", "OUT1", "OUT2", "OUT3", "OUT4", "OUT5", "OUT6", "OUT7",
        "OUT8", "OUT9", "OUT10", "OUT11", "OUT12", "OUT13", "OUT14", "OUT15", "OE", "SDO", "REXT",
        "VDD",
    ],
    supply: Some(Supply { vcc: "VDD", ..Supply::vcc_to_gnd(3_300, 5_000, 5_500) }),
    outputs: &[&SINK, &SERIAL],
    contents: None,
    documents: &[Document::new(
        "FM6047 Datasheet (Chinese)",
        "1.0",
        "FM6047 16-channel constant current LED driver, datasheet (Chinese)",
        "https://datasheet.lcsc.com/datasheet/pdf/a50ffd9a0de2996a25a68731fb47fb57.pdf?productCode=C2887412",
    )],
    symbols: &[
        ("tpd(OE-OUT)", "Delay from OE to an output"),
        ("tpd(CLK-SDO)", "Delay from CLK to SDO"),
    ],
    columns: &[Column {
        from: Voltage::from_mv(3_300),
        parameters: PARAMETERS,
        add: |sim, pin, parameters, _| {
            add(sim, pinout(pin), Timing::of(parameters, sim));
            None
        },
    }],
};

/// The nets of the chip's pins, from the net on each pin of [`FM6047`] by name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        sdi: pin("SDI"),
        clk: pin("CLK"),
        le: pin("LE"),
        oe: pin("OE"),
        out: OUT.map(pin),
        sdo: pin("SDO"),
    }
}

const OUT: [&str; 16] = [
    "OUT0", "OUT1", "OUT2", "OUT3", "OUT4", "OUT5", "OUT6", "OUT7", "OUT8", "OUT9", "OUT10",
    "OUT11", "OUT12", "OUT13", "OUT14", "OUT15",
];

/// Put an FM6047 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let sink = SINK.of(sim);
    let chip = Fm6047 {
        sdi: In::new(sim, pins.sdi).named("SDI"),
        clk: In::new(sim, pins.clk).named("CLK"),
        le: In::new(sim, pins.le).named("LE"),
        oe: In::new(sim, pins.oe).named("OE"),
        out: pins.out.map(|net| Out::delayed(sim, net, timing.oe_to_out, &sink)),
        sdo: Out::delayed(sim, pins.sdo, timing.clk_to_sdo, SERIAL.of(sim)).push_pull(sim, "SDO"),
        pulls: [
            (sim.driver_add(pins.le, PULL), Drive::PullDown),
            (sim.driver_add(pins.oe, PULL), Drive::PullUp),
        ],
        required: timing.requirements,
        shift: UNKNOWN,
        latch: UNKNOWN,
        shown: UNKNOWN,
        clocks: 0,
        clocked_at: None,
        before: [Level::Unknown; 4],
    };
    sim.powered_spawn(move |cx| {
        let mut chip = chip.clone();
        async move {
            chip.power_up(cx);
            loop {
                first(chip.inputs().map(In::changed)).await;
                chip.step(cx);
            }
        }
    });
}

/// The bits of OUT0 to OUT15, each of which may not be known.
type Word = [Option<bool>; 16];

const UNKNOWN: Word = [None; 16];

/// An FM6047 on the board: its pins, its registers and what its task has seen
/// of its inputs.
#[derive(Clone)]
struct Fm6047 {
    sdi: In,
    clk: In,
    le: In,
    oe: In,
    out: [Out; 16],
    sdo: Out,
    pulls: [(DriverId, Drive); 2],
    required: Requirements,
    /// reg1 on page 3.
    shift: Word,
    /// latch1.
    latch: Word,
    /// reg2, which the outputs show.
    shown: Word,
    /// The rising edges of CLK since LE rose.
    clocks: u32,
    /// When CLK last rose.
    clocked_at: Option<Time>,
    /// The levels of [`Fm6047::inputs`] before this instant's changes.
    before: [Level; 4],
}

impl Fm6047 {
    fn inputs(&self) -> [In; 4] {
        [self.sdi, self.clk, self.le, self.oe]
    }

    fn power_up(&mut self, cx: TaskCx) {
        for (driver, drive) in self.pulls {
            cx.drive(driver, drive);
        }
        self.before = self.inputs().map(In::level);
        self.sdo.drive_after(Drive::Unknown, Time::ZERO);
        self.outputs_drive();
    }

    /// Act on the inputs' changes at this instant.
    ///
    /// LE comes after CLK, so that an edge of CLK with that of LE counts, and
    /// OE after LE, so that data that is latched as OE falls is shown. The
    /// datasheet asks for no time between LE and OE.
    fn step(&mut self, cx: TaskCx) {
        self.pulses_check(cx);
        let before = self.before;
        let now = self.inputs().map(In::level);
        self.before = now;
        let rose = |input: usize| before[input] != Level::High && now[input] == Level::High;
        let fell = |input: usize| before[input] != Level::Low && now[input] == Level::Low;
        if rose(LE) {
            self.clocks = 0;
        }
        if before[SDI] != now[SDI] && self.is_soon_after_clk(cx, self.required.sdi_after_clk) {
            cx.report(Finding::hold_time(self.sdi.net(), cx.now(), "SDI after CLK↑"));
        }
        if rose(CLK) {
            self.clock(cx);
        }
        if fell(LE) {
            if self.is_soon_after_clk(cx, self.required.le_after_clk) {
                cx.report(Finding::hold_time(self.le.net(), cx.now(), "LE↓ after CLK↑"));
            }
            self.command(cx);
        }
        if fell(OE) {
            self.shown = self.latch;
        }
        if before[OE] != now[OE] {
            self.outputs_drive();
        }
    }

    /// Whether CLK rose less than `hold` ago.
    fn is_soon_after_clk(&self, cx: TaskCx, hold: Time) -> bool {
        self.clocked_at.is_some_and(|at| cx.now() - at < hold)
    }

    /// Report the pulses that just ended too short.
    fn pulses_check(&self, cx: TaskCx) {
        let Requirements { clk_pulse, le_pulse, le_low, oe_pulse, .. } = self.required;
        let [_, clk, le, oe] = self.before;
        let (low, high) = (("CLK low", clk_pulse), ("CLK high", clk_pulse));
        pulse_check(cx, self.clk, clk, Some(low), Some(high));
        let (low, high) = (("LE low", le_low), ("LE high", le_pulse));
        pulse_check(cx, self.le, le, Some(low), Some(high));
        let (low, high) = (("OE low", oe_pulse), ("OE high", oe_pulse));
        pulse_check(cx, self.oe, oe, Some(low), Some(high));
    }

    /// Shift SDI in at a rising edge of CLK.
    fn clock(&mut self, cx: TaskCx) {
        let at = cx.now();
        let too_soon =
            |input: In, limit: Time| input.previous().is_some() && at - input.changed_at() < limit;
        if too_soon(self.sdi, self.required.sdi_before_clk) {
            cx.report(Finding::setup_time(self.sdi.net(), at, "SDI before CLK↑"));
        }
        let (limit, by) = match self.le.level() {
            Level::High => (self.required.le_high_before_clk, "LE↑ before CLK↑"),
            _ => (self.required.le_low_before_clk, "LE↓ before CLK↑"),
        };
        if too_soon(self.le, limit) {
            cx.report(Finding::setup_time(self.le.net(), at, by));
        }
        // Another driver's SDO is at a level nobody knows until it is loaded,
        // which is no mistake. One that floats is.
        let bit = match self.sdi.level() {
            Level::Unknown => None,
            _ => self.sdi.sample(),
        };
        self.shift.rotate_right(1);
        self.shift[0] = bit;
        self.sdo.drive(bits::drive(self.shift[15]));
        self.clocks += 1;
        self.clocked_at = Some(at);
    }

    /// Do what LE asks for as it falls.
    fn command(&mut self, cx: TaskCx) {
        let what = match self.clocks {
            // Page 11 latches with no edge of CLK, page 6 with one and page 4
            // with three.
            0 | 1 | 3 => {
                self.latch = self.shift;
                return;
            }
            11 if self.shift == word(REGISTER_1) => return,
            2 => "RESET_OEN, LE high for 2 clocks,",
            5 => "OpenState LATCH, LE high for 5 clocks,",
            10 => "WR_REG3, LE high for 10 clocks,",
            11 => "WR_REG1 with another value than 0xFFCE",
            12 => "WR_REG2, LE high for 12 clocks,",
            _ => "LE high for a number of clocks that is no command",
        };
        cx.fault(ComponentFault::Unmodelled { what });
    }

    /// Drive the outputs as OE and the output register say.
    fn outputs_drive(&mut self) {
        let oe = self.oe.level();
        for (output, bit) in self.out.iter_mut().zip(self.shown) {
            output.drive(match (oe, bit) {
                (Level::High, _) | (_, Some(false)) => Drive::HighZ,
                (Level::Low, Some(true)) => Drive::Low,
                _ => Drive::Unknown,
            });
        }
    }
}

// The places of the inputs in `Fm6047::inputs`.
const SDI: usize = 0;
const CLK: usize = 1;
const LE: usize = 2;
const OE: usize = 3;

/// The bits of `value`, with the most significant at OUT15.
fn word(value: u16) -> Word {
    std::array::from_fn(|bit| Some(value >> bit & 1 != 0))
}

#[cfg(test)]
mod tests;
