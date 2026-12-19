//! The 74LS138: a 3-to-8 line decoder with three enable inputs.
//!
//! Written from Texas Instruments' SN54LS138/SN74LS138 datasheet, SDLS014,
//! revised March 1988, a scan. Other makers' parts behave the same, with
//! their own timing.
//!
//! While G1 is high and G2A and G2B are low, the output that C, B and A
//! name is low, and the others are high. While any enable is inactive,
//! every output is high, whatever the select inputs do (page 2, function
//! table).
//!
//! As with a [`gate`](microsim_logic::gate), an output is driven to a level nobody
//! knows while an input it depends on is not a plain 0 or 1: a select or
//! enable input, unless another enable is inactive. That includes an open
//! input: TTL inputs left open tend to read high, but the datasheet gives
//! them no level.
//!
//! # Timing
//!
//! The datasheet gives the delays by the levels of logic between an input
//! and an output (page 4), and its logic diagram shows which path has which
//! (page 2). Each select input is inverted once for the outputs that decode
//! it as 0, two levels, and twice for those that decode it as 1, three
//! levels. G2A and G2B reach the outputs through two levels, and G1 through
//! three, with an inverter of its own. When several inputs change at once,
//! an output follows after the longest of their delays.

use microsim_core::sim::net::{NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::decoder::{Enable, Input, decoder};
use microsim_logic::package::Package;
use microsim_logic::{Delays, In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A, B and C, A the least significant.
    pub select: [NetId; 3],
    /// G1, active high.
    pub g1: NetId,
    /// G2A, active low.
    pub g2a: NetId,
    /// G2B, active low.
    pub g2b: NetId,
    /// Y0 to Y7, active low.
    pub y: [NetId; 8],
}

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From A, B or C to an output that decodes it as 0: two levels.
    pub select_2: Delays,
    /// From A, B or C to an output that decodes it as 1: three levels.
    pub select_3: Delays,
    /// From G2A or G2B: two levels.
    pub enable_2: Delays,
    /// From G1: three levels.
    pub enable_3: Delays,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing = Timing {
        select_2: Delays::ns(11, 18),
        select_3: Delays::ns(21, 20),
        enable_2: Delays::ns(12, 20),
        enable_3: Delays::ns(14, 13),
    };

    /// The maximum.
    pub const MAX_5V: Timing = Timing {
        select_2: Delays::ns(20, 41),
        select_3: Delays::ns(27, 39),
        enable_2: Delays::ns(18, 32),
        enable_3: Delays::ns(26, 38),
    };
}

/// What contention findings name the outputs by.
const Y: [&str; 8] = ["Y0", "Y1", "Y2", "Y3", "Y4", "Y5", "Y6", "Y7"];

/// Put a 74LS138 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let select = pins.select.map(|net| In::new(sim, net));
    let enable = |net, active| Enable { input: In::new(sim, net), active };
    let enables = [enable(pins.g1, true), enable(pins.g2a, false), enable(pins.g2b, false)];
    let mut names = Y.into_iter();
    let outputs = pins.y.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, Time::ZERO, RESISTANCES).push_pull(sim, name)
    });
    decoder(sim, select, enables, outputs, move |input, output, drive| {
        let delays = match input {
            Input::Select(bit) if output >> bit & 1 == 0 => timing.select_2,
            Input::Select(_) => timing.select_3,
            // G1.
            Input::Enable(0) => timing.enable_3,
            Input::Enable(_) => timing.enable_2,
        };
        delays.to(drive)
    });
}

/// The pins of the SN74LS138's D and N packages: 16, with VCC on 16 and GND on
/// 8.
pub const PACKAGE: Package = Package::dip(16);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        select: [1, 2, 3].map(&pin),
        g1: pin(6),
        g2a: pin(4),
        g2b: pin(5),
        y: [15, 14, 13, 12, 11, 10, 9, 7].map(&pin),
    }
}

#[cfg(test)]
mod tests;
