//! The 74LS161: a synchronous 4-bit binary counter with direct clear.
//!
//! Written from Texas Instruments' SN54LS161A/SN74LS161A datasheet,
//! SDLS060, revised March 1988, a scan that covers the '160 to '163. Other
//! makers' parts behave the same, with their own timing.
//!
//! CLR is active low and acts at once, whatever CLK does: it clears every
//! flip-flop (page 1). While CLR is high, on a rising edge of CLK, the
//! counter takes A to D while LOAD is low, whatever the count enables do.
//! While LOAD is high, it counts up, from 15 to 0, if ENP and ENT are both
//! high, and holds its count if either is low (pages 1 and 2). RCO is high
//! while ENT is high and the count is 15 (page 2, and the logic diagram on
//! page 7).
//!
//! The inputs are checked against the recommended operating conditions of
//! the SN74LS161A (page 14), and what misses them is reported as a
//! [`PulseDuration`](microsim_core::FindingKind::PulseDuration),
//! [`SetupTime`](microsim_core::FindingKind::SetupTime) or
//! [`HoldTime`](microsim_core::FindingKind::HoldTime) finding. The model
//! still acts on such an input as if it had been met: on hardware, what
//! happens is not known. Page 2 says that the function "will be dictated
//! solely by the conditions meeting the stable setup and hold times", so
//! the inputs are checked around the edges at which they decide anything:
//! LOAD at every edge, A to D at an edge that loads, and ENP and ENT at an
//! edge that does not. The maximum clock frequency, 25 MHz, is checked
//! too, between the edges that clock the counter, though two minimum clock
//! pulses of 25 ns make 20 MHz, so a clock too fast misses those first.
//!
//! The datasheet does not say what the counter holds after power-up. The
//! model does not know either: until it is loaded or cleared, its outputs
//! are driven to levels nobody knows. A count that is partly unknown still
//! counts: a bit whose carry in is known stays known. A data input driven
//! to a level nobody knows is loaded as a bit nobody knows. While CLR floats
//! or is at a level nobody knows, so is the count. A CLR, LOAD, ENP, ENT or
//! data input that floats or is at a level nobody knows when an edge
//! samples it is a finding: TTL inputs left open tend to read high, but the
//! datasheet gives them no level.
//!
//! # Timing
//!
//! The outputs follow CLK, CLR and ENT after the delays of the switching
//! characteristics (page 15). The datasheet gives no delay from CLR to RCO,
//! which is gated from the flip-flops' outputs (page 7): the model takes
//! the delay from CLR to Q.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::Delays;
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::counter;
use super::outputs::LS_STANDARD;
use super::supply::LS;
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

/// Propagation delays, from the datasheet's switching characteristics at
/// VCC = 5 V and 25 °C (page 15), and what the chip asks of its inputs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, from CLK to any Q, whether LOAD is high or low.
    pub clock_to_q: Delays,
    /// tPLH and tPHL, from CLK to RCO.
    pub clock_to_rco: Delays,
    /// tPLH and tPHL, from ENT to RCO.
    pub ent_to_rco: Delays,
    /// tPHL, from CLR to any Q.
    pub clear_to_q: Time,
    /// What is checked on the inputs. Inputs that do not meet it are
    /// findings.
    pub requirements: Requirements,
}

/// The maximum clock frequency, and minimum pulse widths, setup times and
/// hold time, from the SN74LS161A's recommended operating conditions
/// (page 14).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Requirements {
    /// fclock, the clock frequency, at most.
    pub max_clock_hz: u64,
    /// tw(clock), CLK high or low.
    pub clock_pulse: Time,
    /// tw(clear), CLR low.
    pub clear_pulse: Time,
    /// tsu, A to D before CLK↑.
    pub data_before_clk: Time,
    /// tsu, ENP or ENT before CLK↑.
    pub enable_before_clk: Time,
    /// tsu, LOAD before CLK↑, low or in its inactive state alike.
    pub load_before_clk: Time,
    /// tsu, CLR in its inactive state before CLK↑.
    pub clr_before_clk: Time,
    /// th, any input after CLK↑.
    pub after_clk: Time,
}

impl Requirements {
    /// The SN74LS161A's minimum.
    pub const SN74LS161A: Requirements = Requirements {
        max_clock_hz: 25_000_000,
        clock_pulse: Time::from_ns(25),
        clear_pulse: Time::from_ns(20),
        data_before_clk: Time::from_ns(20),
        enable_before_clk: Time::from_ns(20),
        load_before_clk: Time::from_ns(20),
        clr_before_clk: Time::from_ns(25),
        after_clk: Time::from_ns(3),
    };
}

impl Timing {
    /// Typical, with the minimum requirements.
    pub const TYPICAL_5V: Timing = Timing {
        clock_to_q: Delays::ns(13, 18),
        clock_to_rco: Delays::ns(20, 18),
        ent_to_rco: Delays::ns(9, 9),
        clear_to_q: Time::from_ns(20),
        requirements: Requirements::SN74LS161A,
    };

    /// The maximum, with the minimum requirements.
    pub const MAX_5V: Timing = Timing {
        clock_to_q: Delays::ns(24, 27),
        clock_to_rco: Delays::ns(35, 35),
        ent_to_rco: Delays::ns(14, 14),
        clear_to_q: Time::from_ns(28),
        requirements: Requirements::SN74LS161A,
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, requirements: Requirements, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            clock_to_q: Delays { rise: time("tPLH(CLK-Q)"), fall: time("tPHL(CLK-Q)") },
            clock_to_rco: Delays { rise: time("tPLH(CLK-RCO)"), fall: time("tPHL(CLK-RCO)") },
            ent_to_rco: Delays { rise: time("tPLH(ENT-RCO)"), fall: time("tPHL(ENT-RCO)") },
            clear_to_q: time("tPHL(CLR-Q)"),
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

/// Put a 74LS161 on the board.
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
    let timing = counter::Timing {
        clock_to_q: timing.clock_to_q,
        clock_to_rco: timing.clock_to_rco,
        ent_to_rco: timing.ent_to_rco,
        clear_to_q: timing.clear_to_q,
        clear_to_rco: timing.clear_to_q,
    };
    counter::add(sim, pins, &NAMES, timing, required, &LS_STANDARD);
}

/// The SN74LS161A's delays, typical and at most, at VCC = 5 V and 25 °C.
pub const TABLE: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_5V;
    Table {
        rows: &[
            Row::delay("tPLH(CLK-RCO)", TYPICAL.clock_to_rco.rise, MAX.clock_to_rco.rise),
            Row::delay("tPHL(CLK-RCO)", TYPICAL.clock_to_rco.fall, MAX.clock_to_rco.fall),
            Row::delay("tPLH(CLK-Q)", TYPICAL.clock_to_q.rise, MAX.clock_to_q.rise),
            Row::delay("tPHL(CLK-Q)", TYPICAL.clock_to_q.fall, MAX.clock_to_q.fall),
            Row::delay("tPLH(ENT-RCO)", TYPICAL.ent_to_rco.rise, MAX.ent_to_rco.rise),
            Row::delay("tPHL(ENT-RCO)", TYPICAL.ent_to_rco.fall, MAX.ent_to_rco.fall),
            Row::delay("tPHL(CLR-Q)", TYPICAL.clear_to_q, MAX.clear_to_q),
        ],
    }
};

/// TI's SN74LS161A, from pages 1, 14 and 15 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS161A: Description = Description {
    names: &[("SN74LS161AD", "D16"), ("SN74LS161AN", "N16"), ("SN74LS161ANS", "NS16")],
    pins: &[
        "CLR", "CLK", "A", "B", "C", "D", "ENP", "GND", "LOAD", "ENT", "QD", "QC", "QB", "QA",
        "RCO", "VCC",
    ],
    supply: Some(LS),
    outputs: &[&LS_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SDLS060",
        "1988-03",
        "SN54160 thru SN54163, SN54LS160A thru SN54LS163A, SN54S162, SN54S163, SN74160 thru SN74163, SN74LS160A thru SN74LS163A, SN74S162, SN74S163 synchronous 4-bit counters, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls161a.pdf",
    )],
    symbols: &[
        ("tPLH(CLK-RCO)", "Delay from CLK to RCO rising"),
        ("tPHL(CLK-RCO)", "Delay from CLK to RCO falling"),
        ("tPLH(CLK-Q)", "Delay from CLK to Q rising"),
        ("tPHL(CLK-Q)", "Delay from CLK to Q falling"),
        ("tPLH(ENT-RCO)", "Delay from ENT to RCO rising"),
        ("tPHL(ENT-RCO)", "Delay from ENT to RCO falling"),
        ("tPHL(CLR-Q)", "Delay from CLR to Q falling"),
    ],
    columns: &[Column {
        from: Voltage::from_mv(4750),
        parameters: TABLE,
        add: |sim, pin, parameters, _| {
            add(sim, pinout(pin), Timing::of(parameters, Requirements::SN74LS161A, sim));
            None
        },
    }],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74LS161A`] by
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
