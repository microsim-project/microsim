//! The 74HC04: six inverters.
//!
//! Written from Texas Instruments' SNx4HC04 datasheet, SCLS078 rev H. Other
//! makers' parts behave the same, with their own timing.
//!
//! In each inverter, Y is the inverse of A (table 8-1). Y follows its input
//! by tpd (section 6.7). As with every [`gate`], while an input is not a
//! plain 0 or 1, Y is driven to a level nobody knows.

use microsim_core::sim::{Sim, Time};

use microsim_logic::{In, OneInput, Out, gate};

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
const Y: [&str; 6] = ["74HC04 1Y", "74HC04 2Y", "74HC04 3Y", "74HC04 4Y", "74HC04 5Y", "74HC04 6Y"];

/// Put a 74HC04 on the board, with its 6 inverters on `inverters`.
pub fn add(sim: &mut Sim, inverters: [OneInput; 6], timing: Timing) {
    for (pins, name) in inverters.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a)];
        let output = Out::delayed(sim, pins.y, timing.propagation).push_pull(sim, name);
        gate(sim, inputs, output, |[a]| !a);
    }
}

#[cfg(test)]
mod tests;
