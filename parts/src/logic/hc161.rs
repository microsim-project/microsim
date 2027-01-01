//! The 74HC161: a synchronous 4-bit binary counter with direct clear.
//!
//! Written from Texas Instruments' SN54HC161/SN74HC161 datasheet, SCLS297
//! rev D. Other makers' parts behave the same, with their own timing.
//!
//! CLR is active low and acts at once: it "sets all four of the flip-flop
//! outputs low, regardless of the levels of the CLK, load (LOAD), or enable
//! inputs" (page 2). While CLR is high, on a rising edge of CLK, the
//! counter takes A to D while LOAD is low, "regardless of the levels of the
//! enable inputs". While LOAD is high, it counts up, from 15 to 0, if ENP
//! and ENT are both high, and holds its count if either is low. RCO is high
//! while ENT is high and the count is 15 (page 2, and the logic diagram on
//! page 3).
//!
//! The inputs are checked against the timing requirements (page 7), and
//! what misses them is reported as a
//! [`ClockFrequency`](microsim_core::FindingKind::ClockFrequency),
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration),
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) or
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) finding. The model
//! still acts on such an input as if it had been met: on hardware, what
//! happens is not known. Page 2 says that the function "is dictated solely
//! by the conditions meeting the stable setup and hold times", so the
//! inputs are checked around the edges at which they decide anything: LOAD
//! at every edge, A to D at an edge that loads, and ENP and ENT at an edge
//! that does not. The table gives a setup time for LOAD low only. The model
//! asks the same of LOAD returning high, which decides between loading and
//! counting just as much. The clock frequency is checked between the edges
//! that clock the counter.
//!
//! The datasheet does not say what the counter holds after power-up. The
//! model does not know either: until it is loaded or cleared, its outputs
//! are driven to levels nobody knows. A count that is partly unknown still
//! counts: a bit whose carry in is known stays known. A data input driven
//! to a level nobody knows is loaded as a bit nobody knows. While CLR floats
//! or is at a level nobody knows, so is the count. A CLR, LOAD, ENP, ENT or
//! data input that floats or is at a level nobody knows when an edge
//! samples it is a finding: "All unused inputs of the device must be held
//! at VCC or GND" (page 6, note 3).
//!
//! # Timing
//!
//! The outputs follow CLK, CLR and ENT after the delays of the switching
//! characteristics (page 8). The datasheet gives tPLH and tPHL as one
//! figure, tpd (page 9, note E), so rising and falling outputs take the
//! same time.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::Delays;
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::counter;
use super::outputs::HC_STANDARD;
use super::supply::HC;
use crate::description::{Column, Description};

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// CLR, active low.
    pub clr: NetId,
    /// CLK.
    pub clk: NetId,
    /// LOAD, active low.
    pub load: NetId,
    /// ENP, a count enable.
    pub enp: NetId,
    /// ENT, the other count enable, which also enables RCO.
    pub ent: NetId,
    /// A to D, A the least significant.
    pub data: [NetId; 4],
    /// QA to QD, QA the least significant.
    pub q: [NetId; 4],
    /// RCO, the ripple carry output.
    pub rco: NetId,
}

/// Propagation delays, tpd and tPHL, from the datasheet's switching
/// characteristics at a load of 50 pF (page 8), and what the chip asks of
/// its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From CLK to any Q.
    pub clock_to_q: Time,
    /// From CLK to RCO.
    pub clock_to_rco: Time,
    /// From ENT to RCO.
    pub ent_to_rco: Time,
    /// From CLR to any Q.
    pub clear_to_q: Time,
    /// From CLR to RCO.
    pub clear_to_rco: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// The maximum clock frequency, and minimum pulse durations, setup times
/// and hold time, from the timing requirements (page 7).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// fclock, the clock frequency, at most.
    pub max_clock_hz: u64,
    /// tw, CLK high or low.
    pub clock_pulse: Time,
    /// tw, CLR low.
    pub clear_pulse: Time,
    /// tsu, A to D before CLK↑.
    pub data_before_clk: Time,
    /// tsu, ENP or ENT before CLK↑.
    pub enable_before_clk: Time,
    /// tsu, LOAD low before CLK↑. The model asks it of LOAD high too.
    pub load_before_clk: Time,
    /// tsu, CLR inactive before CLK↑.
    pub clr_before_clk: Time,
    /// th, all synchronous inputs after CLK↑.
    pub after_clk: Time,
}

impl Requirements {
    /// What the chip asks at 25 °C, at VCC = 4.5 V.
    pub const AT_25C_4V5: Requirements = Requirements {
        max_clock_hz: 31_000_000,
        clock_pulse: Time::from_ns(16),
        clear_pulse: Time::from_ns(16),
        data_before_clk: Time::from_ns(30),
        enable_before_clk: Time::from_ns(34),
        load_before_clk: Time::from_ns(27),
        clr_before_clk: Time::from_ns(25),
        after_clk: Time::ZERO,
    };

    /// What the SN74HC161 asks over −40 °C to 85 °C, at VCC = 2 V.
    pub const SN74_2V: Requirements = Requirements {
        max_clock_hz: 5_000_000,
        clock_pulse: Time::from_ns(100),
        clear_pulse: Time::from_ns(100),
        data_before_clk: Time::from_ns(190),
        enable_before_clk: Time::from_ns(215),
        load_before_clk: Time::from_ns(170),
        clr_before_clk: Time::from_ns(155),
        after_clk: Time::ZERO,
    };

    /// What the SN74HC161 asks over −40 °C to 85 °C, at VCC = 4.5 V.
    pub const SN74_4V5: Requirements = Requirements {
        max_clock_hz: 25_000_000,
        clock_pulse: Time::from_ns(20),
        clear_pulse: Time::from_ns(20),
        data_before_clk: Time::from_ns(38),
        enable_before_clk: Time::from_ns(43),
        load_before_clk: Time::from_ns(34),
        clr_before_clk: Time::from_ns(31),
        after_clk: Time::ZERO,
    };
}

impl Timing {
    /// Typical, at VCC = 4.5 V and 25 °C, with what the chip asks at 25 °C.
    pub const TYPICAL_4V5: Timing = Timing {
        clock_to_q: Time::from_ns(25),
        clock_to_rco: Time::from_ns(24),
        ent_to_rco: Time::from_ns(17),
        clear_to_q: Time::from_ns(21),
        clear_to_rco: Time::from_ns(22),
        requirements: Requirements::AT_25C_4V5,
    };

    /// The maximum at VCC = 4.5 V and 25 °C, with what the chip asks at 25 °C.
    pub const MAX_25C_4V5: Timing = Timing {
        clock_to_q: Time::from_ns(41),
        clock_to_rco: Time::from_ns(43),
        ent_to_rco: Time::from_ns(39),
        clear_to_q: Time::from_ns(42),
        clear_to_rco: Time::from_ns(44),
        requirements: Requirements::AT_25C_4V5,
    };

    /// The SN74HC161's maximum over −40 °C to 85 °C, at VCC = 4.5 V, with
    /// what it asks there.
    pub const MAX_SN74_4V5: Timing = Timing {
        clock_to_q: Time::from_ns(51),
        clock_to_rco: Time::from_ns(54),
        ent_to_rco: Time::from_ns(49),
        clear_to_q: Time::from_ns(53),
        clear_to_rco: Time::from_ns(55),
        requirements: Requirements::SN74_4V5,
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, requirements: Requirements, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            clock_to_rco: time("tpd(CLK-RCO)"),
            clock_to_q: time("tpd(CLK-Q)"),
            ent_to_rco: time("tpd(ENT-RCO)"),
            clear_to_q: time("tPHL(CLR-Q)"),
            clear_to_rco: time("tPHL(CLR-RCO)"),
            requirements,
        }
    }
}

/// What findings name the chip's pins and requirements by.
const NAMES: counter::Names = counter::Names {
    clr: "CLR",
    clk: "CLK",
    load: "LOAD",
    enables: [
        ["ENP", "ENP before CLK↑", "ENP after CLK↑"],
        ["ENT", "ENT before CLK↑", "ENT after CLK↑"],
    ],
    data: [
        ["A", "A before CLK↑", "A after CLK↑", "QA"],
        ["B", "B before CLK↑", "B after CLK↑", "QB"],
        ["C", "C before CLK↑", "C after CLK↑", "QC"],
        ["D", "D before CLK↑", "D after CLK↑", "QD"],
    ],
    rco: "RCO",
    clr_low: "CLR low",
    clk_low: "CLK low",
    clk_high: "CLK high",
    clk_frequency: "CLK frequency",
    clr_before_clk: "CLR inactive before CLK↑",
    load_before_clk: "LOAD before CLK↑",
    load_after_clk: "LOAD after CLK↑",
};

/// Put a 74HC161 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let pins = counter::Pins {
        clr: pins.clr,
        clk: pins.clk,
        load: pins.load,
        enp: pins.enp,
        ent: pins.ent,
        data: pins.data,
        q: pins.q,
        rco: pins.rco,
    };
    let required = timing.requirements;
    let required = counter::Requirements {
        max_clock_hz: required.max_clock_hz,
        clock_low: required.clock_pulse,
        clock_high: Some(required.clock_pulse),
        clear_pulse: required.clear_pulse,
        data_before_clk: required.data_before_clk,
        enable_before_clk: required.enable_before_clk,
        load_before_clk: required.load_before_clk,
        clr_before_clk: required.clr_before_clk,
        data_after_clk: required.after_clk,
        enable_after_clk: required.after_clk,
        load_after_clk: required.after_clk,
    };
    let both = |time: Time| Delays { rise: time, fall: time };
    let timing = counter::Timing {
        clock_to_q: both(timing.clock_to_q),
        clock_to_rco: both(timing.clock_to_rco),
        ent_to_rco: both(timing.ent_to_rco),
        clear_to_q: timing.clear_to_q,
        clear_to_rco: timing.clear_to_rco,
    };
    counter::add(sim, pins, &NAMES, timing, required, &HC_STANDARD);
}

/// The SN74HC161's delays at VCC = 2 V: typical at 25 °C, and at most over −40
/// °C to 85 °C.
pub const SN74_2V: Table = Table {
    rows: &[
        Row::delay("tpd(CLK-RCO)", Time::from_ns(83), Time::from_ns(270)),
        Row::delay("tpd(CLK-Q)", Time::from_ns(80), Time::from_ns(255)),
        Row::delay("tpd(ENT-RCO)", Time::from_ns(62), Time::from_ns(245)),
        Row::delay("tPHL(CLR-Q)", Time::from_ns(105), Time::from_ns(265)),
        Row::delay("tPHL(CLR-RCO)", Time::from_ns(110), Time::from_ns(275)),
    ],
};

/// The SN74HC161's delays at VCC = 4.5 V: typical at 25 °C, and at most over
/// −40 °C to 85 °C.
pub const SN74_4V5: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_4V5;
    const MAX: Timing = Timing::MAX_SN74_4V5;
    Table {
        rows: &[
            Row::delay("tpd(CLK-RCO)", TYPICAL.clock_to_rco, MAX.clock_to_rco),
            Row::delay("tpd(CLK-Q)", TYPICAL.clock_to_q, MAX.clock_to_q),
            Row::delay("tpd(ENT-RCO)", TYPICAL.ent_to_rco, MAX.ent_to_rco),
            Row::delay("tPHL(CLR-Q)", TYPICAL.clear_to_q, MAX.clear_to_q),
            Row::delay("tPHL(CLR-RCO)", TYPICAL.clear_to_rco, MAX.clear_to_rco),
        ],
    }
};

/// TI's SN74HC161, from pages 1 and 6 to 8 of its datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HC161: Description = Description {
    names: &[
        ("SN74HC161D", "D16"),
        ("SN74HC161N", "N16"),
        ("SN74HC161NS", "NS16"),
        ("SN74HC161PW", "PW16"),
    ],
    pins: &[
        "CLR", "CLK", "A", "B", "C", "D", "ENP", "GND", "LOAD", "ENT", "QD", "QC", "QB", "QA",
        "RCO", "VCC",
    ],
    supply: Some(HC),
    outputs: &[&HC_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SCLS297",
        "D",
        "SN54HC161, SN74HC161 4-bit synchronous binary counters, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hc161.pdf",
    )],
    symbols: &[
        ("tpd(CLK-RCO)", "Delay from CLK to RCO"),
        ("tpd(CLK-Q)", "Delay from CLK to Q"),
        ("tpd(ENT-RCO)", "Delay from ENT to RCO"),
        ("tPHL(CLR-Q)", "Delay from CLR to Q"),
        ("tPHL(CLR-RCO)", "Delay from CLR to RCO"),
    ],
    columns: &[
        Column {
            from: Voltage::from_volts(2),
            parameters: SN74_2V,
            add: |sim, pin, parameters, _| {
                add(sim, pinout(pin), Timing::of(parameters, Requirements::SN74_2V, sim));
                None
            },
        },
        Column {
            from: Voltage::from_mv(4500),
            parameters: SN74_4V5,
            add: |sim, pin, parameters, _| {
                add(sim, pinout(pin), Timing::of(parameters, Requirements::SN74_4V5, sim));
                None
            },
        },
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74HC161`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        clr: pin("CLR"),
        clk: pin("CLK"),
        load: pin("LOAD"),
        enp: pin("ENP"),
        ent: pin("ENT"),
        data: ["A", "B", "C", "D"].map(pin),
        q: ["QA", "QB", "QC", "QD"].map(pin),
        rco: pin("RCO"),
    }
}

#[cfg(test)]
mod tests;
