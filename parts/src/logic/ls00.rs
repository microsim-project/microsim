//! The 74LS00: four 2-input NAND gates.
//!
//! Written from Texas Instruments' SNx4LS00 datasheet, SDLS025D. Other makers'
//! parts behave the same, with their own timing.
//!
//! In each gate, Y is low while A and B are both high, and high otherwise
//! (table 1). Y rises tPLH and falls tPHL after its inputs change (section
//! 6.9). As with every [`gate`], while an input is not a plain 0 or 1, Y is
//! driven to a level nobody knows. That includes an open input: TTL inputs left
//! open tend to read high, but the datasheet gives them no level.

use microsim_core::param::{Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::gates::two_inputs;
use super::outputs::LS_STANDARD;
use super::supply::LS;
use crate::description::{Add, Column, Description};
use crate::gate::{TwoInputs, gate};

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH, from A or B to Y rising.
    pub rise: Time,
    /// tPHL, from A or B to Y falling.
    pub fall: Time,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing = Timing { rise: Time::from_ns(9), fall: Time::from_ns(10) };

    /// The maximum.
    pub const MAX_5V: Timing = Timing { rise: Time::from_ns(15), fall: Time::from_ns(15) };
}

/// What contention findings name the outputs by.
const Y: [&str; 4] = ["1Y", "2Y", "3Y", "4Y"];

/// Put a 74LS00 on the board, with its 4 gates on `gates`.
pub fn add(sim: &mut Builder, gates: [TwoInputs; 4], timing: Timing) {
    let through = LS_STANDARD.of(sim);
    for (pins, name) in gates.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a), In::new(sim, pins.b)];
        let output = Out::delayed_by_edge(sim, pins.y, timing.rise, timing.fall, &through)
            .push_pull(sim, name);
        gate(sim, inputs, output, |[a, b]| !(a && b));
    }
}

/// The SN74LS00's delays, typical and at most, at VCC = 5 V and 25 °C.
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
    add(sim, two_inputs(pin), timing);
    None
};

/// TI's SN74LS00, from sections 5, 6.3 and 6.9 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS00: Description = Description {
    names: &[
        ("SN74LS00D", "D14"),
        ("SN74LS00DB", "DB14"),
        ("SN74LS00N", "N14"),
        ("SN74LS00NS", "NS14"),
    ],
    pins: &["1A", "1B", "1Y", "2A", "2B", "2Y", "GND", "3Y", "3B", "3A", "4Y", "4B", "4A", "VCC"],
    supply: Some(LS),
    outputs: &[&LS_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SDLS025",
        "D",
        "SNx400, SNx4LS00 and SNx4S00 quadruple 2-input positive-NAND gates, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls00.pdf",
    )],
    symbols: &[
        ("tPLH", "Delay from A or B to Y rising"),
        ("tPHL", "Delay from A or B to Y falling"),
    ],
    columns: &[Column { from: Voltage::from_mv(4750), parameters: TABLE, add: ADD }],
};

#[cfg(test)]
mod tests;
