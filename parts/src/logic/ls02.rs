//! The 74LS02: four 2-input NOR gates.
//!
//! Written from Texas Instruments' SN54LS02/SN74LS02 datasheet, SDLS027,
//! revised March 1988, a scan without section numbers. Other makers' parts
//! behave the same, with their own timing.
//!
//! In each gate, Y is high while A and B are both low, and low otherwise
//! (page 1, function table). Y rises tPLH and falls tPHL after its inputs
//! change (page 4). As with every [`gate`], while an input is not a plain
//! 0 or 1, Y is driven to a level nobody knows. That includes an open
//! input: TTL inputs left open tend to read high, but the datasheet gives
//! them no level.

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
    pub const TYPICAL_5V: Timing = Timing { rise: Time::from_ns(10), fall: Time::from_ns(10) };

    /// The maximum.
    pub const MAX_5V: Timing = Timing { rise: Time::from_ns(15), fall: Time::from_ns(15) };
}

/// What contention findings name the outputs by.
const Y: [&str; 4] = ["1Y", "2Y", "3Y", "4Y"];

/// Put a 74LS02 on the board, with its 4 gates on `gates`.
pub fn add(sim: &mut Builder, gates: [TwoInputs; 4], timing: Timing) {
    let through = LS_STANDARD.of(sim);
    for (pins, name) in gates.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a), In::new(sim, pins.b)];
        let output = Out::delayed_by_edge(sim, pins.y, timing.rise, timing.fall, &through)
            .push_pull(sim, name);
        gate(sim, inputs, output, |[a, b]| !(a || b));
    }
}

/// The SN74LS02's delays, typical and at most, at VCC = 5 V and 25 °C.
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

/// TI's SN74LS02, from pages 1 and 4 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS02: Description = Description {
    names: &[("SN74LS02D", "D14"), ("SN74LS02N", "N14")],
    pins: &["1Y", "1A", "1B", "2Y", "2A", "2B", "GND", "3A", "3B", "3Y", "4A", "4B", "4Y", "VCC"],
    supply: Some(LS),
    outputs: &[&LS_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SDLS027",
        "1988-03",
        "SN5402, SN54LS02, SN54S02, SN7402, SN74LS02, SN74S02 quadruple 2-input positive-NOR gates, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls02.pdf",
    )],
    symbols: &[
        ("tPLH", "Delay from A or B to Y rising"),
        ("tPHL", "Delay from A or B to Y falling"),
    ],
    columns: &[Column { from: Voltage::from_mv(4750), parameters: TABLE, add: ADD }],
};

#[cfg(test)]
mod tests;
