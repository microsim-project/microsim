//! The 74HC00: four 2-input NAND gates.
//!
//! Written from Texas Instruments' SNx4HC00 datasheet, SCLS181 rev H. Other
//! makers' parts behave the same, with their own timing.
//!
//! In each gate, Y is low while A and B are both high, and high otherwise
//! (table 8-1). Y follows its inputs by tpd (section 6.7). As with every
//! [`gate`], while an input is not a plain 0 or 1, Y is driven to a level
//! nobody knows.

use microsim_core::param::{Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::gates::two_inputs;
use super::outputs::HC_STANDARD;
use super::supply::HC;
use crate::description::{Add, Column, Description};
use crate::gate::{TwoInputs, gate};

/// The propagation delay, from the datasheet's section 6.7.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, from A or B to Y.
    pub propagation: Time,
}

impl Timing {
    /// Typical, at VCC = 4.5 V and 25 °C.
    pub const TYPICAL_4V5: Timing = Timing { propagation: Time::from_ns(9) };

    /// The SN74HC00's maximum over −40 °C to 85 °C, at VCC = 4.5 V.
    pub const MAX_SN74_4V5: Timing = Timing { propagation: Time::from_ns(23) };
}

/// What contention findings name the outputs by.
const Y: [&str; 4] = ["1Y", "2Y", "3Y", "4Y"];

/// Put a 74HC00 on the board, with its 4 gates on `gates`.
pub fn add(sim: &mut Builder, gates: [TwoInputs; 4], timing: Timing) {
    let through = HC_STANDARD.of(sim);
    for (pins, name) in gates.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a), In::new(sim, pins.b)];
        let output = Out::delayed(sim, pins.y, timing.propagation, &through).push_pull(sim, name);
        gate(sim, inputs, output, |[a, b]| !(a && b));
    }
}

/// The SN74HC00's delay at VCC = 2 V: typical at 25 °C, and at most over −40 °C
/// to 85 °C.
pub const SN74_2V: Table =
    Table { rows: &[Row::delay("tpd", Time::from_ns(45), Time::from_ns(115))] };

/// The SN74HC00's delay at VCC = 4.5 V: typical at 25 °C, and at most over −40
/// °C to 85 °C.
pub const SN74_4V5: Table = {
    const TYPICAL: Time = Timing::TYPICAL_4V5.propagation;
    const MAX: Time = Timing::MAX_SN74_4V5.propagation;
    Table { rows: &[Row::delay("tpd", TYPICAL, MAX)] }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    let timing = Timing { propagation: parameters.time("tpd", sim) };
    add(sim, two_inputs(pin), timing);
    None
};

/// TI's SN74HC00, from table 5-1 and sections 6.3 and 6.7 of its datasheet.
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HC00: Description = Description {
    names: &[
        ("SN74HC00D", "D14"),
        ("SN74HC00DB", "DB14"),
        ("SN74HC00N", "N14"),
        ("SN74HC00NS", "NS14"),
        ("SN74HC00PW", "PW14"),
    ],
    pins: &["1A", "1B", "1Y", "2A", "2B", "2Y", "GND", "3Y", "3A", "3B", "4Y", "4A", "4B", "VCC"],
    supply: Some(HC),
    outputs: &[&HC_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SCLS181",
        "H",
        "SNx4HC00 quadruple 2-input NAND gates, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hc00.pdf",
    )],
    symbols: &[("tpd", "Delay from A or B to Y")],
    columns: &[
        Column { from: Voltage::from_volts(2), parameters: SN74_2V, add: ADD },
        Column { from: Voltage::from_mv(4500), parameters: SN74_4V5, add: ADD },
    ],
};

#[cfg(test)]
mod tests;
