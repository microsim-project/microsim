//! The 74HCT139: two 2-to-4 line decoders, each with an enable input.
//!
//! Written from Texas Instruments' CDx4HC139 datasheet, SCHS148D, revised
//! October 2003, which covers the CD74HCT139, by page, as it has no section
//! numbers. Other makers' parts behave the same, with their own timing.
//!
//! In each decoder, while E̅ is low, the output that A1 and A0 name is low,
//! and the others are high. While E̅ is high, every output is high,
//! whatever A1 and A0 do (page 2, truth table). The two decoders are
//! "independent" (page 1) and share nothing but the supply.
//!
//! As with a [`gate`](microsim_logic::gate), an output is driven to a level
//! nobody knows while an input it depends on is not a plain 0 or 1: E̅, or
//! A1 or A0 while E̅ is low.
//!
//! # Timing
//!
//! The outputs follow the select and enable inputs after the delays of the
//! switching specifications (page 5), which give tPLH and tPHL as one
//! figure.

use microsim_core::sim::net::{NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::decoder::{Enable, Input, decoder};
use microsim_logic::package::Package;
use microsim_logic::{In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets of one decoder's pins, by the names of the datasheet's page 1
/// without the decoder's number.
#[derive(Clone, Copy, Debug)]
pub struct Decoder {
    /// A0 and A1, A0 the least significant.
    pub select: [NetId; 2],
    /// E̅, active low.
    pub e: NetId,
    /// Y0 to Y3, active low.
    pub y: [NetId; 4],
}

/// The propagation delays, tPLH and tPHL, from the datasheet's switching
/// specifications for the HCT types (page 5).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From A0 or A1 to any output.
    pub select_to_y: Time,
    /// From E̅ to any output.
    pub enable_to_y: Time,
}

impl Timing {
    /// Typical, at VCC = 5 V, 25 °C and a load of 15 pF.
    pub const TYPICAL_5V: Timing =
        Timing { select_to_y: Time::from_ns(14), enable_to_y: Time::from_ns(14) };

    /// The maximum at 25 °C, at VCC = 4.5 V and a load of 50 pF.
    pub const MAX_25C_4V5: Timing =
        Timing { select_to_y: Time::from_ns(34), enable_to_y: Time::from_ns(34) };

    /// The maximum over −40 °C to 85 °C, at VCC = 4.5 V and a load of
    /// 50 pF.
    pub const MAX_85C_4V5: Timing =
        Timing { select_to_y: Time::from_ns(43), enable_to_y: Time::from_ns(43) };

    /// The maximum over −55 °C to 125 °C, at VCC = 4.5 V and a load of
    /// 50 pF.
    pub const MAX_125C_4V5: Timing =
        Timing { select_to_y: Time::from_ns(51), enable_to_y: Time::from_ns(51) };
}

/// What contention findings name each decoder's outputs by.
const Y: [[&str; 4]; 2] = [["1Y0", "1Y1", "1Y2", "1Y3"], ["2Y0", "2Y1", "2Y2", "2Y3"]];

/// Put a 74HCT139 on the board, with decoders 1 and 2 on `decoders`.
pub fn add(sim: &mut Builder, decoders: [Decoder; 2], timing: Timing) {
    for (pins, names) in decoders.into_iter().zip(Y) {
        let select = pins.select.map(|net| In::new(sim, net));
        let enables = [Enable { input: In::new(sim, pins.e), active: false }];
        let mut names = names.into_iter();
        let outputs = pins.y.map(|net| {
            let name = names.next().expect("a name for each output");
            Out::delayed(sim, net, timing.select_to_y, RESISTANCES).push_pull(sim, name)
        });
        decoder(sim, select, enables, outputs, move |input, _, _| match input {
            Input::Select(_) => timing.select_to_y,
            Input::Enable(_) => timing.enable_to_y,
        });
    }
}

/// The pins of the CD74HCT139's PDIP and SOIC packages: 16, with VCC on 16
/// and GND on 8.
pub const PACKAGE: Package = Package::dip(16);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> [Decoder; 2] {
    [
        Decoder { select: [pin(2), pin(3)], e: pin(1), y: [4, 5, 6, 7].map(&pin) },
        Decoder { select: [pin(14), pin(13)], e: pin(15), y: [12, 11, 10, 9].map(&pin) },
    ]
}

#[cfg(test)]
mod tests;
