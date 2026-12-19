//! The 74LS139: two 2-to-4 line decoders, each with an enable input.
//!
//! Written from Texas Instruments' SN54LS139A/SN74LS139A datasheet,
//! SDLS013A, revised March 1988, a scan. Other makers' parts behave the
//! same, with their own timing.
//!
//! In each decoder, while G is low, the output that B and A name is low,
//! and the others are high. While G is high, every output is high, whatever
//! B and A do (page 1, function table). The two decoders share nothing but
//! the supply.
//!
//! As with a [`gate`](microsim_logic::gate), an output is driven to a level nobody
//! knows while an input it depends on is not a plain 0 or 1: G, or B or A
//! while G is low. That includes an open input: TTL inputs left open tend
//! to read high, but the datasheet gives them no level.
//!
//! # Timing
//!
//! The datasheet gives the delays by the levels of logic between an input
//! and an output (page 3), and its logic diagram shows which path has which
//! (page 2). Each select input is inverted once for the outputs that decode
//! it as 0, two levels, and twice for those that decode it as 1, three
//! levels. G reaches the outputs through two levels. When several inputs
//! change at once, an output follows after the longest of their delays.

use microsim_core::sim::net::{NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::decoder::{Enable, Input, decoder};
use microsim_logic::package::Package;
use microsim_logic::{Delays, In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets of one decoder's pins, by the names of the datasheet's page 1
/// without the decoder's number.
#[derive(Clone, Copy, Debug)]
pub struct Decoder {
    /// A and B, A the least significant.
    pub select: [NetId; 2],
    /// G, active low.
    pub g: NetId,
    /// Y0 to Y3, active low.
    pub y: [NetId; 4],
}

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From A or B to an output that decodes it as 0: two levels.
    pub select_2: Delays,
    /// From A or B to an output that decodes it as 1: three levels.
    pub select_3: Delays,
    /// From G: two levels.
    pub enable: Delays,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing = Timing {
        select_2: Delays::ns(13, 22),
        select_3: Delays::ns(18, 25),
        enable: Delays::ns(16, 21),
    };

    /// The maximum.
    pub const MAX_5V: Timing = Timing {
        select_2: Delays::ns(20, 33),
        select_3: Delays::ns(29, 38),
        enable: Delays::ns(24, 32),
    };
}

/// What contention findings name each decoder's outputs by.
const Y: [[&str; 4]; 2] = [["1Y0", "1Y1", "1Y2", "1Y3"], ["2Y0", "2Y1", "2Y2", "2Y3"]];

/// Put a 74LS139 on the board, with decoders 1 and 2 on `decoders`.
pub fn add(sim: &mut Builder, decoders: [Decoder; 2], timing: Timing) {
    for (pins, names) in decoders.into_iter().zip(Y) {
        let select = pins.select.map(|net| In::new(sim, net));
        let enables = [Enable { input: In::new(sim, pins.g), active: false }];
        let mut names = names.into_iter();
        let outputs = pins.y.map(|net| {
            let name = names.next().expect("a name for each output");
            Out::delayed(sim, net, Time::ZERO, RESISTANCES).push_pull(sim, name)
        });
        decoder(sim, select, enables, outputs, move |input, output, drive| {
            let delays = match input {
                Input::Select(bit) if output >> bit & 1 == 0 => timing.select_2,
                Input::Select(_) => timing.select_3,
                Input::Enable(_) => timing.enable,
            };
            delays.to(drive)
        });
    }
}

/// The pins of the SN74LS139A's D and N packages: 16, with VCC on 16 and GND on
/// 8.
pub const PACKAGE: Package = Package::dip(16);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> [Decoder; 2] {
    [
        Decoder { select: [pin(2), pin(3)], g: pin(1), y: [4, 5, 6, 7].map(&pin) },
        Decoder { select: [pin(14), pin(13)], g: pin(15), y: [12, 11, 10, 9].map(&pin) },
    ]
}

#[cfg(test)]
mod tests;
