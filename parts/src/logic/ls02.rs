//! The 74LS02: four 2-input NOR gates.
//!
//! Written from Texas Instruments' SN54LS02/SN74LS02 datasheet, SDLS027,
//! revised March 1988, a scan without section numbers. Other makers' parts
//! behave the same, with their own timing.
//!
//! In each gate, Y is high while A and B are both low, and low otherwise
//! (page 1, function table). Y rises tPLH and falls tPHL after its inputs
//! change (page 4). As with every [`gate`], while an input is not a plain
//! 0 or 1, Y is driven to a level nobody knows. That includes an open
//! input: TTL inputs left open tend to read high, but the datasheet gives
//! them no level.

use microsim_core::sim::net::{NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::package::Package;
use microsim_logic::{In, Out, TwoInputs, gate};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH, from A or B to Y rising.
    pub rise: Time,
    /// tPHL, from A or B to Y falling.
    pub fall: Time,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing = Timing { rise: Time::from_ns(10), fall: Time::from_ns(10) };

    /// The maximum.
    pub const MAX_5V: Timing = Timing { rise: Time::from_ns(15), fall: Time::from_ns(15) };
}

/// What contention findings name the outputs by.
const Y: [&str; 4] = ["1Y", "2Y", "3Y", "4Y"];

/// Put a 74LS02 on the board, with its 4 gates on `gates`.
pub fn add(sim: &mut Builder, gates: [TwoInputs; 4], timing: Timing) {
    for (pins, name) in gates.into_iter().zip(Y) {
        let inputs = [In::new(sim, pins.a), In::new(sim, pins.b)];
        let output = Out::delayed_by_edge(sim, pins.y, timing.rise, timing.fall, RESISTANCES)
            .push_pull(sim, name);
        gate(sim, inputs, output, |[a, b]| !(a || b));
    }
}

/// The pins of the SN74LS02's D and N packages: 14, with VCC on 14 and GND on
/// 7.
pub const PACKAGE: Package = Package::dip(14);

/// The nets of the gates in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> [TwoInputs; 4] {
    [(2, 3, 1), (5, 6, 4), (8, 9, 10), (11, 12, 13)].map(|(a, b, y)| TwoInputs {
        a: pin(a),
        b: pin(b),
        y: pin(y),
    })
}

#[cfg(test)]
mod tests;
