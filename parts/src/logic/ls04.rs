//! The 74LS04: six inverters.
//!
//! Written from Texas Instruments' SN54LS04/SN74LS04 datasheet, SDLS029C, by
//! page, as it has no section numbers. Other makers' parts behave the same,
//! with their own timing.
//!
//! In each inverter, Y is high while A is low, and low while A is high (page 2,
//! function table). Y rises tPLH and falls tPHL after A changes (page 6). As
//! with every [`gate`], while an input is not a plain 0 or 1, Y is driven to a
//! level nobody knows. That includes an open input: TTL inputs left open tend
//! to read high, but the datasheet gives them no level. Note 3 on page 6 asks
//! for "all unused inputs" to be held at VCC or GND.

use microsim_core::param::{Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::gates::one_input;
use super::supply::LS;
use crate::description::{Add, Column, Description};
use crate::gate::{OneInput, gate};
use crate::output::{Loaded, Output, Voltages};

/// The outputs. The datasheet has 0.25 V as typical at 8 mA too, where those of
/// the other 74LS gates have 0.35 V.
const OUTPUT: Output = Output::new(&[Voltages::low(4_750, Loaded::volts(250, 500, 8_000))]);

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH, from A to Y rising.
    pub rise: Time,
    /// tPHL, from A to Y falling.
    pub fall: Time,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing = Timing { rise: Time::from_ns(9), fall: Time::from_ns(10) };

    /// The maximum.
    pub const MAX_5V: Timing = Timing { rise: Time::from_ns(15), fall: Time::from_ns(15) };
}

/// What contention findings name the outputs by.
const Y: [&str; 6] = ["1Y", "2Y", "3Y", "4Y", "5Y", "6Y"];

/// Put a 74LS04 on the board, with its 6 inverters on `inverters`.
pub fn add(sim: &mut Builder, inverters: [OneInput; 6], timing: Timing) {
    let through = OUTPUT.of(sim);
    for (pins, name) in inverters.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a)];
        let output = Out::delayed_by_edge(sim, pins.y, timing.rise, timing.fall, &through)
            .push_pull(sim, name);
        gate(sim, inputs, output, |[a]| !a);
    }
}

/// The SN74LS04's delays, typical and at most, at VCC = 5 V and 25 °C.
pub const TABLE: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_5V;
    Table {
        rows: &[
            Row::delay("tPLH", TYPICAL.rise, MAX.rise),
            Row::delay("tPHL", TYPICAL.fall, MAX.fall),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    let timing = Timing { rise: parameters.time("tPLH", sim), fall: parameters.time("tPHL", sim) };
    add(sim, one_input(pin), timing);
    None
};

/// TI's SN74LS04, from pages 1 and 6 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS04: Description = Description {
    names: &[
        ("SN74LS04D", "D14"),
        ("SN74LS04DB", "DB14"),
        ("SN74LS04N", "N14"),
        ("SN74LS04NS", "NS14"),
    ],
    pins: &["1A", "1Y", "2A", "2Y", "3A", "3Y", "GND", "4Y", "4A", "5Y", "5A", "6Y", "6A", "VCC"],
    supply: Some(LS),
    outputs: &[&OUTPUT],
    contents: None,
    documents: &[Document::new(
        "SDLS029",
        "C",
        "SN5404, SN54LS04, SN54S04, SN7404, SN74LS04, SN74S04 hex inverters, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls04.pdf",
    )],
    symbols: &[("tPLH", "Delay from A to Y rising"), ("tPHL", "Delay from A to Y falling")],
    columns: &[Column { from: Voltage::from_mv(4750), parameters: TABLE, add: ADD }],
};

#[cfg(test)]
mod tests;
