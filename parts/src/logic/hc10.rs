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

use microsim_core::sim::net::{NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::package::Package;
use microsim_logic::{In, Out, ThreeInputs, gate};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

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
    for (pins, name) in gates.into_iter().zip(Y) {
        let inputs = [pins.a, pins.b, pins.c].map(|net| In::new(sim, net));
        let output =
            Out::delayed(sim, pins.y, timing.propagation, RESISTANCES).push_pull(sim, name);
        gate(sim, inputs, output, |[a, b, c]| !(a && b && c));
    }
}

/// The pins of the SN74HC10's D, N, NS, PW and J packages: 14, with VCC on
/// 14 and GND on 7.
pub const PACKAGE: Package = Package::dip(14);

/// The nets of the gates in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> [ThreeInputs; 3] {
    [(1, 2, 13, 12), (3, 4, 5, 6), (9, 10, 11, 8)].map(|(a, b, c, y)| ThreeInputs {
        a: pin(a),
        b: pin(b),
        c: pin(c),
        y: pin(y),
    })
}

#[cfg(test)]
mod tests;
