//! The 74HC04: six inverters.
//!
//! Written from Texas Instruments' SNx4HC04 datasheet, SCLS078 rev H. Other
//! makers' parts behave the same, with their own timing.
//!
//! In each inverter, Y is the inverse of A (table 8-1). Y follows its input
//! by tpd (section 6.7). As with every [`gate`], while an input is not a
//! plain 0 or 1, Y is driven to a level nobody knows.

use microsim_core::param::{Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::gates::one_input;
use super::outputs::HC_STANDARD;
use super::supply::HC;
use crate::description::{Add, Column, Description};
use crate::gate::{OneInput, gate};

/// The propagation delay, from the datasheet's section 6.7.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, from A to Y.
    pub propagation: Time,
}

impl Timing {
    /// Typical, at VCC = 4.5 V and 25 °C.
    pub const TYPICAL_4V5: Timing = Timing { propagation: Time::from_ns(9) };

    /// The SN74HC04's maximum over −40 °C to 85 °C, at VCC = 4.5 V.
    pub const MAX_SN74_4V5: Timing = Timing { propagation: Time::from_ns(24) };
}

/// What contention findings name the outputs by.
const Y: [&str; 6] = ["1Y", "2Y", "3Y", "4Y", "5Y", "6Y"];

/// Put a 74HC04 on the board, with its 6 inverters on `inverters`.
pub fn add(sim: &mut Builder, inverters: [OneInput; 6], timing: Timing) {
    let through = HC_STANDARD.of(sim);
    for (pins, name) in inverters.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a)];
        let output = Out::delayed(sim, pins.y, timing.propagation, &through).push_pull(sim, name);
        gate(sim, inputs, output, |[a]| !a);
    }
}

/// The SN74HC04's delay at VCC = 2 V: typical at 25 °C, and at most over −40 °C
/// to 85 °C.
pub const SN74_2V: Table =
    Table { rows: &[Row::delay("tpd", Time::from_ns(45), Time::from_ns(120))] };

/// The SN74HC04's delay at VCC = 4.5 V: typical at 25 °C, and at most over −40
/// °C to 85 °C.
pub const SN74_4V5: Table = {
    const TYPICAL: Time = Timing::TYPICAL_4V5.propagation;
    const MAX: Time = Timing::MAX_SN74_4V5.propagation;
    Table { rows: &[Row::delay("tpd", TYPICAL, MAX)] }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    let timing = Timing { propagation: parameters.time("tpd", sim) };
    add(sim, one_input(pin), timing);
    None
};

/// TI's SN74HC04, from sections 5, 6.3 and 6.7 of its datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HC04: Description = Description {
    names: &[
        ("SN74HC04D", "D14"),
        ("SN74HC04DB", "DB14"),
        ("SN74HC04N", "N14"),
        ("SN74HC04NS", "NS14"),
        ("SN74HC04PW", "PW14"),
    ],
    pins: &["1A", "1Y", "2A", "2Y", "3A", "3Y", "GND", "4Y", "4A", "5Y", "5A", "6Y", "6A", "VCC"],
    supply: Some(HC),
    outputs: &[&HC_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SCLS078",
        "H",
        "SNx4HC04 hex inverters, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hc04.pdf",
    )],
    symbols: &[("tpd", "Delay from A to Y")],
    columns: &[
        Column { from: Voltage::from_volts(2), parameters: SN74_2V, add: ADD },
        Column { from: Voltage::from_mv(4500), parameters: SN74_4V5, add: ADD },
    ],
};

#[cfg(test)]
mod tests;
