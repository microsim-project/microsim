//! The 74HC32: four 2-input OR gates.
//!
//! Written from Texas Instruments' SNx4HC32 datasheet, SCLS200 rev F. Other
//! makers' parts behave the same, with their own timing.
//!
//! In each gate, Y is low while A and B are both low, and high otherwise
//! (table 8-1). Y follows its inputs by tpd (section 6.8). As with every
//! [`gate`], while an input is not a plain 0 or 1, Y is driven to a level
//! nobody knows.

use microsim_core::sim::net::{NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::package::Package;
use microsim_logic::{In, Out, TwoInputs, gate};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The propagation delay, from the datasheet's section 6.8.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, from A or B to Y.
    pub propagation: Time,
}

impl Timing {
    /// Typical, at VCC = 4.5 V and 25 °C.
    pub const TYPICAL_4V5: Timing = Timing { propagation: Time::from_ns(10) };

    /// The SN74HC32's maximum over −40 °C to 85 °C, at VCC = 4.5 V.
    pub const MAX_SN74_4V5: Timing = Timing { propagation: Time::from_ns(25) };
}

/// What contention findings name the outputs by.
const Y: [&str; 4] = ["1Y", "2Y", "3Y", "4Y"];

/// Put a 74HC32 on the board, with its 4 gates on `gates`.
pub fn add(sim: &mut Builder, gates: [TwoInputs; 4], timing: Timing) {
    for (pins, name) in gates.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a), In::new(sim, pins.b)];
        let output =
            Out::delayed(sim, pins.y, timing.propagation, RESISTANCES).push_pull(sim, name);
        gate(sim, inputs, output, |[a, b]| a || b);
    }
}

/// The pins of the SN74HC32's D, DB, N, NS and PW packages: 14, with VCC
/// on 14 and GND on 7.
pub const PACKAGE: Package = Package::dip(14);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> [TwoInputs; 4] {
    [(1, 2, 3), (4, 5, 6), (9, 10, 8), (12, 13, 11)].map(|(a, b, y)| TwoInputs {
        a: pin(a),
        b: pin(b),
        y: pin(y),
    })
}

#[cfg(test)]
mod tests;
