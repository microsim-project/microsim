//! The 74HCT138: a 3-to-8 line decoder with three enable inputs.
//!
//! Written from Texas Instruments' CDx4HC138 datasheet, SCHS147 rev J,
//! which covers the CD74HCT138. Other makers' parts behave the same, with
//! their own timing. The 74HC138 has other input levels and other timing,
//! and is [`hc138`](super::hc138).
//!
//! While G2 is high and G̅0 and G̅1 are low, the output that A2, A1 and A0
//! name is low, and the others are high. While any enable is inactive,
//! every output is high, whatever the address inputs do (table 7-1).
//!
//! As with a [`gate`](microsim_logic::gate), an output is driven to a level
//! nobody knows while an input it depends on is not a plain 0 or 1: an
//! address or enable input, unless another enable is inactive.
//!
//! # Timing
//!
//! Section 5.5 gives the HCT types' delays from the address inputs and
//! from G2 to the outputs of the 'HCT138. From G̅0 and G̅1 it gives a delay
//! only for the 'HCT238, the same decoder with active-high outputs, and at
//! a load of 15 pF rather than 50 pF. The model takes that delay for the
//! 'HCT138 too: it is the longer of the two strobe delays, and the only
//! one the datasheet gives for these inputs. Section 5.5 gives a typical
//! delay only from the address inputs, so the model offers the maximum
//! delays alone.

use microsim_core::sim::net::{NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::decoder::{Enable, Input, decoder};
use microsim_logic::package::Package;
use microsim_logic::{In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets the chip's pins are on, by the names of the datasheet's
/// section 4.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0 to A2, A0 the least significant.
    pub address: [NetId; 3],
    /// G̅0, active low.
    pub g0: NetId,
    /// G̅1, active low.
    pub g1: NetId,
    /// G2, active high.
    pub g2: NetId,
    /// Y0 to Y7, active low.
    pub y: [NetId; 8],
}

/// The maximum propagation delays, tpd, from the datasheet's section 5.5
/// at VCC = 4.5 V.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From A0, A1 or A2 to any Y, at a load of 50 pF.
    pub address_to_y: Time,
    /// From G2 to any Y, at a load of 50 pF.
    pub g2_to_y: Time,
    /// From G̅0 or G̅1 to any Y: the 'HCT238's, at a load of 15 pF.
    pub g0_g1_to_y: Time,
}

impl Timing {
    /// The maximum at 25 °C.
    pub const MAX_25C_4V5: Timing = Timing {
        address_to_y: Time::from_ns(35),
        g2_to_y: Time::from_ns(35),
        g0_g1_to_y: Time::from_ns(40),
    };

    /// The maximum over −40 °C to 85 °C.
    pub const MAX_85C_4V5: Timing = Timing {
        address_to_y: Time::from_ns(44),
        g2_to_y: Time::from_ns(44),
        g0_g1_to_y: Time::from_ns(50),
    };

    /// The maximum over −55 °C to 125 °C.
    pub const MAX_125C_4V5: Timing = Timing {
        address_to_y: Time::from_ns(53),
        g2_to_y: Time::from_ns(53),
        g0_g1_to_y: Time::from_ns(60),
    };
}

/// What contention findings name the outputs by.
const Y: [&str; 8] = ["Y0", "Y1", "Y2", "Y3", "Y4", "Y5", "Y6", "Y7"];

/// Put a 74HCT138 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let address = pins.address.map(|net| In::new(sim, net));
    let enable = |net, active| Enable { input: In::new(sim, net), active };
    let enables = [enable(pins.g0, false), enable(pins.g1, false), enable(pins.g2, true)];
    let mut names = Y.into_iter();
    let outputs = pins.y.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, timing.address_to_y, RESISTANCES).push_pull(sim, name)
    });
    decoder(sim, address, enables, outputs, move |input, _, _| match input {
        Input::Select(_) => timing.address_to_y,
        Input::Enable(2) => timing.g2_to_y,
        Input::Enable(_) => timing.g0_g1_to_y,
    });
}

/// The pins of the CD74HCT138's N, D, NS and PW packages: 16, with VCC on
/// 16 and GND on 8.
pub const PACKAGE: Package = Package::dip(16);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        address: [1, 2, 3].map(&pin),
        g0: pin(4),
        g1: pin(5),
        g2: pin(6),
        y: [15, 14, 13, 12, 11, 10, 9, 7].map(&pin),
    }
}

#[cfg(test)]
mod tests;
