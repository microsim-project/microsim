//! The 74HC154: a 4-to-16 line decoder with two enable inputs.
//!
//! Written from Texas Instruments' CD74HC154 datasheet, SCHS152 rev D.
//! Other makers' parts behave the same, with their own timing.
//!
//! While E1 and E2 are both low, the output that A3 to A0 name is low, and
//! the others are high. While either enable is high, every output is
//! high, whatever the address does (the truth table).
//!
//! As with a [`gate`](microsim_logic::gate), an output is driven to a level nobody
//! knows while an input it depends on is not a plain 0 or 1: an address or
//! enable input, unless the other enable is high.

use microsim_core::sim::net::{NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::decoder::{Enable, Input, decoder};
use microsim_logic::package::Package;
use microsim_logic::{In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets the chip's pins are on, by the names of the datasheet's
/// pinout.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0 to A3, A0 the least significant.
    pub address: [NetId; 4],
    /// E1, active low.
    pub e1: NetId,
    /// E2, active low.
    pub e2: NetId,
    /// Y0 to Y15, active low.
    pub y: [NetId; 16],
}

/// Propagation delays, from the datasheet's switching specifications.
///
/// The datasheet gives no typical delay at VCC = 4.5 V, only maxima.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, from the address to an output.
    pub address_to_y: Time,
    /// tPLH and tPHL, from E1 or E2 to an output.
    pub enable_to_y: Time,
}

impl Timing {
    /// The maximum at VCC = 4.5 V, 25 °C and a 50 pF load.
    pub const MAX_25C_4V5: Timing =
        Timing { address_to_y: Time::from_ns(35), enable_to_y: Time::from_ns(35) };

    /// The maximum over −40 °C to 85 °C, at VCC = 4.5 V and a 50 pF load.
    pub const MAX_85C_4V5: Timing =
        Timing { address_to_y: Time::from_ns(44), enable_to_y: Time::from_ns(44) };
}

/// What contention findings name the outputs by.
const Y: [&str; 16] = [
    "Y0", "Y1", "Y2", "Y3", "Y4", "Y5", "Y6", "Y7", "Y8", "Y9", "Y10", "Y11", "Y12", "Y13", "Y14",
    "Y15",
];

/// Put a 74HC154 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let address = pins.address.map(|net| In::new(sim, net));
    let enables = [pins.e1, pins.e2].map(|net| Enable { input: In::new(sim, net), active: false });
    let mut names = Y.into_iter();
    let outputs = pins.y.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, timing.address_to_y, RESISTANCES).push_pull(sim, name)
    });
    decoder(sim, address, enables, outputs, move |input, _, _| match input {
        Input::Select(_) => timing.address_to_y,
        Input::Enable(_) => timing.enable_to_y,
    });
}

/// The pins of the CD74HC154's PDIP and SOIC packages: 24, with VCC on 24
/// and GND on 12.
pub const PACKAGE: Package = Package::dip(24);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        address: [23, 22, 21, 20].map(&pin),
        e1: pin(18),
        e2: pin(19),
        y: [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 14, 15, 16, 17].map(&pin),
    }
}

#[cfg(test)]
mod tests;
