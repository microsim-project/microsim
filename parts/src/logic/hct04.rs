//! The 74HCT04: six inverters.
//!
//! Written from Texas Instruments' SNx4HCT04 datasheet, SCLS042 rev F.
//! Other makers' parts behave the same, with their own timing. The 74HC04
//! has other input levels and other timing, and is [`hc04`](super::hc04).
//!
//! In each inverter, Y is high while A is low, and low while A is high
//! (table 7-1). Y follows its input by tpd (section 5.5). As with every
//! [`gate`], while an input is not a plain 0 or 1, Y is driven to a level
//! nobody knows.

use microsim_core::param::{Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::gates::one_input;
use super::outputs::HC_STANDARD;
use super::supply::HCT;
use crate::description::{Add, Column, Description};
use crate::gate::{OneInput, gate};

/// The propagation delay, from the datasheet's section 5.5, at a load of
/// 50 pF.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, from A to Y.
    pub propagation: Time,
}

impl Timing {
    /// Typical, at VCC = 4.5 V and 25 °C.
    pub const TYPICAL_4V5: Timing = Timing { propagation: Time::from_ns(14) };

    /// The maximum at 25 °C, at VCC = 4.5 V.
    pub const MAX_25C_4V5: Timing = Timing { propagation: Time::from_ns(20) };

    /// The SN74HCT04's maximum over −40 °C to 85 °C, at VCC = 4.5 V.
    pub const MAX_SN74_4V5: Timing = Timing { propagation: Time::from_ns(25) };
}

/// What contention findings name the outputs by.
const Y: [&str; 6] = ["1Y", "2Y", "3Y", "4Y", "5Y", "6Y"];

/// Put a 74HCT04 on the board, with its 6 inverters on `inverters`.
pub fn add(sim: &mut Builder, inverters: [OneInput; 6], timing: Timing) {
    let through = HC_STANDARD.of(sim);
    for (pins, name) in inverters.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a)];
        let output = Out::delayed(sim, pins.y, timing.propagation, &through).push_pull(sim, name);
        gate(sim, inputs, output, |[a]| !a);
    }
}

/// The SN74HCT04's delay at VCC = 4.5 V: typical at 25 °C, and at most over −40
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

/// TI's SN74HCT04, from sections 4, 5.2 and 5.5 of its datasheet.
///
/// Its column for 5.5 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HCT04: Description = Description {
    names: &[
        ("SN74HCT04D", "D14"),
        ("SN74HCT04N", "N14"),
        ("SN74HCT04NS", "NS14"),
        ("SN74HCT04PW", "PW14"),
    ],
    pins: &["1A", "1Y", "2A", "2Y", "3A", "3Y", "GND", "4Y", "4A", "5Y", "5A", "6Y", "6A", "VCC"],
    supply: Some(HCT),
    outputs: &[&HC_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SCLS042",
        "F",
        "SN54HCT04, SN74HCT04 hex inverters, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hct04.pdf",
    )],
    symbols: &[("tpd", "Delay from A to Y")],
    columns: &[Column { from: Voltage::from_mv(4500), parameters: SN74_4V5, add: ADD }],
};

#[cfg(test)]
mod tests;
