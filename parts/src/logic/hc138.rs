//! The 74HC138: a 3-to-8 line decoder with three enable inputs.
//!
//! Written from Texas Instruments' SNx4HC138 datasheet, SCLS107 rev G.
//! Other makers' parts behave the same, with their own timing.
//!
//! While G1 is high and G2A and G2B are low, the output that C, B and A
//! name is low, and the others are high. While any enable is inactive,
//! every output is high, whatever the select inputs do (table 8-1).
//!
//! As with a [`gate`](microsim_logic::gate), an output is driven to a level nobody
//! knows while an input it depends on is not a plain 0 or 1: a select or
//! enable input, unless another enable is inactive.

use microsim_core::sim::net::{NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::decoder::{Enable, Input, decoder};
use microsim_logic::{In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets the chip's pins are on, by the names of the datasheet's
/// section 5.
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

/// Propagation delays, from the datasheet's sections 6.9 and 6.10.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, from A, B or C to any Y.
    pub select_to_y: Time,
    /// tpd, from an enable to any Y.
    pub enable_to_y: Time,
}

impl Timing {
    /// Typical, at VCC = 4.5 V, 25 °C and a 50 pF load.
    pub const TYPICAL_4V5: Timing =
        Timing { select_to_y: Time::from_ns(18), enable_to_y: Time::from_ns(18) };

    /// The SN74HC138's maximum over −40 °C to 85 °C, at VCC = 4.5 V and a
    /// 50 pF load.
    pub const MAX_SN74_4V5: Timing =
        Timing { select_to_y: Time::from_ns(45), enable_to_y: Time::from_ns(39) };
}

/// What contention findings name the outputs by.
const Y: [&str; 8] = ["Y0", "Y1", "Y2", "Y3", "Y4", "Y5", "Y6", "Y7"];

/// Put a 74HC138 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let select = pins.select.map(|net| In::new(sim, net));
    let enable = |net, active| Enable { input: In::new(sim, net), active };
    let enables = [enable(pins.g1, true), enable(pins.g2a, false), enable(pins.g2b, false)];
    let mut names = Y.into_iter();
    let outputs = pins.y.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, timing.select_to_y, RESISTANCES).push_pull(sim, name)
    });
    decoder(sim, select, enables, outputs, move |input, _, _| match input {
        Input::Select(_) => timing.select_to_y,
        Input::Enable(_) => timing.enable_to_y,
    });
}

#[cfg(test)]
mod tests;
