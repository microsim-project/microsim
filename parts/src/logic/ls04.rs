//! The 74LS04: six inverters.
//!
//! Written from Texas Instruments' SN54LS04/SN74LS04 datasheet, SDLS029C, by
//! page, as it has no section numbers. Other makers' parts behave the same,
//! with their own timing.
//!
//! In each inverter, Y is high while A is low, and low while A is high (page 2,
//! function table). Y rises tPLH and falls tPHL after A changes (page 6). As
//! with every [`gate`], while an input is not a plain 0 or 1, Y is driven to a
//! level nobody knows. That includes an open input: TTL inputs left open tend
//! to read high, but the datasheet gives them no level. Note 3 on page 6 asks
//! for "all unused inputs" to be held at VCC or GND.

use microsim_core::sim::net::{NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::package::Package;
use microsim_logic::{In, OneInput, Out, gate};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH, from A to Y rising.
    pub rise: Time,
    /// tPHL, from A to Y falling.
    pub fall: Time,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing = Timing { rise: Time::from_ns(9), fall: Time::from_ns(10) };

    /// The maximum.
    pub const MAX_5V: Timing = Timing { rise: Time::from_ns(15), fall: Time::from_ns(15) };
}

/// What contention findings name the outputs by.
const Y: [&str; 6] = ["1Y", "2Y", "3Y", "4Y", "5Y", "6Y"];

/// Put a 74LS04 on the board, with its 6 inverters on `inverters`.
pub fn add(sim: &mut Builder, inverters: [OneInput; 6], timing: Timing) {
    for (pins, name) in inverters.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a)];
        let output = Out::delayed_by_edge(sim, pins.y, timing.rise, timing.fall, RESISTANCES)
            .push_pull(sim, name);
        gate(sim, inputs, output, |[a]| !a);
    }
}

/// The pins of the SN74LS04's D, DB, N and NS packages: 14, with VCC on 14 and
/// GND on 7.
pub const PACKAGE: Package = Package::dip(14);

/// The nets of the inverters in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> [OneInput; 6] {
    [(1, 2), (3, 4), (5, 6), (9, 8), (11, 10), (13, 12)]
        .map(|(a, y)| OneInput { a: pin(a), y: pin(y) })
}

#[cfg(test)]
mod tests;
