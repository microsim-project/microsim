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

use microsim_core::sim::net::{NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::package::Package;
use microsim_logic::{In, OneInput, Out, gate};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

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
    for (pins, name) in inverters.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a)];
        let output =
            Out::delayed(sim, pins.y, timing.propagation, RESISTANCES).push_pull(sim, name);
        gate(sim, inputs, output, |[a]| !a);
    }
}

/// The pins of the SN74HCT04's D, N, NS and PW packages: 14, with VCC on
/// 14 and GND on 7.
pub const PACKAGE: Package = Package::dip(14);

/// The nets of the inverters in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> [OneInput; 6] {
    [(1, 2), (3, 4), (5, 6), (9, 8), (11, 10), (13, 12)]
        .map(|(a, y)| OneInput { a: pin(a), y: pin(y) })
}

#[cfg(test)]
mod tests;
