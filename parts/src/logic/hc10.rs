//! The 74HC10: three 3-input NAND gates.
//!
//! Written from Texas Instruments' SNx4HC10 datasheet, SCLS083 rev E.
//! Other makers' parts behave the same, with their own timing.
//!
//! In each gate, Y is low while A, B and C are all high, and high otherwise
//! (table 8-1). Y follows its inputs by tpd (section 6.6). As with every
//! [`gate`], while an input is not a plain 0 or 1, Y is driven to a level
//! nobody knows. That includes an open input: the datasheet gives a CMOS
//! input no level of its own (section 8.3.2).

use microsim_core::param::{Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::gates::three_inputs;
use super::outputs::HC_STANDARD;
use super::supply::HC;
use crate::description::{Add, Column, Description};
use crate::gate::{ThreeInputs, gate};

/// The propagation delay, from the datasheet's section 6.6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, from A, B or C to Y.
    pub propagation: Time,
}

impl Timing {
    /// Typical, at VCC = 4.5 V and 25 °C.
    pub const TYPICAL_4V5: Timing = Timing { propagation: Time::from_ns(10) };

    /// The SN74HC10's maximum over −40 °C to 85 °C, at VCC = 4.5 V.
    pub const MAX_SN74_4V5: Timing = Timing { propagation: Time::from_ns(24) };
}

/// What contention findings name the outputs by.
const Y: [&str; 3] = ["1Y", "2Y", "3Y"];

/// Put a 74HC10 on the board, with its 3 gates on `gates`.
pub fn add(sim: &mut Builder, gates: [ThreeInputs; 3], timing: Timing) {
    let through = HC_STANDARD.of(sim);
    for (pins, name) in gates.into_iter().zip(Y) {
        let inputs = [pins.a, pins.b, pins.c].map(|net| In::new(sim, net));
        let output = Out::delayed(sim, pins.y, timing.propagation, &through).push_pull(sim, name);
        gate(sim, inputs, output, |[a, b, c]| !(a && b && c));
    }
}

/// The SN74HC10's delay at VCC = 2 V: typical at 25 °C, and at most over −40 °C
/// to 85 °C.
pub const SN74_2V: Table =
    Table { rows: &[Row::delay("tpd", Time::from_ns(35), Time::from_ns(120))] };

/// The SN74HC10's delay at VCC = 4.5 V: typical at 25 °C, and at most over −40
/// °C to 85 °C.
pub const SN74_4V5: Table = {
    const TYPICAL: Time = Timing::TYPICAL_4V5.propagation;
    const MAX: Time = Timing::MAX_SN74_4V5.propagation;
    Table { rows: &[Row::delay("tpd", TYPICAL, MAX)] }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    let timing = Timing { propagation: parameters.time("tpd", sim) };
    add(sim, three_inputs(pin), timing);
    None
};

/// TI's SN74HC10, from sections 5, 6.2 and 6.6 of its datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HC10: Description = Description {
    names: &[
        ("SN74HC10D", "D14"),
        ("SN74HC10N", "N14"),
        ("SN74HC10NS", "NS14"),
        ("SN74HC10PW", "PW14"),
    ],
    pins: &["1A", "1B", "2A", "2B", "2C", "2Y", "GND", "3Y", "3A", "3B", "3C", "1Y", "1C", "VCC"],
    supply: Some(HC),
    outputs: &[&HC_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SCLS083",
        "E",
        "SN54HC10, SN74HC10 triple 3-input NAND gates, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hc10.pdf",
    )],
    symbols: &[("tpd", "Delay from A, B or C to Y")],
    columns: &[
        Column { from: Voltage::from_volts(2), parameters: SN74_2V, add: ADD },
        Column { from: Voltage::from_mv(4500), parameters: SN74_4V5, add: ADD },
    ],
};

#[cfg(test)]
mod tests;
