//! The 74HC86: four 2-input XOR gates.
//!
//! Written from Texas Instruments' SNx4HC86 datasheet, SCLS100 rev F. Other
//! makers' parts behave the same, with their own timing.
//!
//! In each gate, Y is high while A and B differ, and low while they are the
//! same (table 8-1). Y follows its inputs by tpd (section 6.6). As with
//! every [`gate`], while an input is not a plain 0 or 1, Y is driven to a
//! level nobody knows.

use microsim_core::sim::{Builder, Time};

use microsim_core::sim::net::Resistances;
use microsim_logic::{In, Out, TwoInputs, gate};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The propagation delay, from the datasheet's section 6.6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, from A or B to Y.
    pub propagation: Time,
}

impl Timing {
    /// Typical, at VCC = 4.5 V and 25 °C.
    pub const TYPICAL_4V5: Timing = Timing { propagation: Time::from_ns(12) };

    /// The SN74HC86's maximum over −40 °C to 85 °C, at VCC = 4.5 V.
    pub const MAX_SN74_4V5: Timing = Timing { propagation: Time::from_ns(25) };
}

/// What contention findings name the outputs by.
const Y: [&str; 4] = ["1Y", "2Y", "3Y", "4Y"];

/// Put a 74HC86 on the board, with its 4 gates on `gates`.
pub fn add(sim: &mut Builder, gates: [TwoInputs; 4], timing: Timing) {
    for (pins, name) in gates.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a), In::new(sim, pins.b)];
        let output =
            Out::delayed(sim, pins.y, timing.propagation, RESISTANCES).push_pull(sim, name);
        gate(sim, inputs, output, |[a, b]| a != b);
    }
}

#[cfg(test)]
mod tests;
