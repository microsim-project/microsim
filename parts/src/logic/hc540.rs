//! The 74HC540: eight inverting buffers with 3-state outputs and two
//! output enables.
//!
//! Written from Texas Instruments' SNx4HC540 datasheet, SCLS007 rev F.
//! Other makers' parts behave the same, with their own timing.
//!
//! Each Y shows the complement of its A while OE1 and OE2 are both low.
//! "If either output-enable (OE1 or OE2) input is high, all eight outputs
//! are in the high-impedance state" (section 7.1 and table 7-1).
//!
//! The outputs are push-pull: while one drives its net, another driver
//! that drives the net too is a
//! [`Contention`](microsim_core::FindingKind::Contention) finding. While an
//! OE floats or is at a level nobody knows and the other is low, the
//! outputs are driven to a level nobody knows, so a bus they share is
//! contended. While either OE is high, the other does not matter. While an
//! enabled output's A is not a plain 0 or 1, as with a
//! [`gate`](microsim_logic::gate), the output is driven to a level nobody
//! knows. Section 9.1 says that inputs "must not ever be left floating".

use microsim_core::sim::net::{Level, NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::buffer::{self, inverting_buffer};
use microsim_logic::package::Package;
use microsim_logic::{In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets the chip's pins are on, by the names of the datasheet's
/// section 4.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// OE1 and OE2, active low.
    pub oe: [NetId; 2],
    /// A1 to A8.
    pub a: [NetId; 8],
    /// Y1 to Y8, Y1 the complement of A1.
    pub y: [NetId; 8],
}

/// Propagation, enable and disable times, from the datasheet's section 5.5
/// at a load of 50 pF.
///
/// The datasheet gives each as one figure for either level (figure 6-1,
/// notes E to G).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, from A to Y.
    pub propagation: Time,
    /// ten, from OE to Y.
    pub enable: Time,
    /// tdis, from OE to Y.
    pub disable: Time,
}

impl Timing {
    /// Typical, at VCC = 4.5 V and 25 °C.
    pub const TYPICAL_4V5: Timing = Timing {
        propagation: Time::from_ns(10),
        enable: Time::from_ns(15),
        disable: Time::from_ns(18),
    };

    /// The maximum at VCC = 4.5 V and 25 °C.
    pub const MAX_25C_4V5: Timing = Timing {
        propagation: Time::from_ns(20),
        enable: Time::from_ns(30),
        disable: Time::from_ns(30),
    };

    /// The SN74HC540's maximum over −40 °C to 85 °C, at VCC = 4.5 V.
    pub const MAX_SN74_4V5: Timing = Timing {
        propagation: Time::from_ns(25),
        enable: Time::from_ns(38),
        disable: Time::from_ns(38),
    };
}

/// What contention findings name the outputs by.
const Y: [&str; 8] = ["Y1", "Y2", "Y3", "Y4", "Y5", "Y6", "Y7", "Y8"];

/// Whether the outputs are enabled while OE1 and OE2 are at `levels`: not
/// while either is high, and nobody knows while neither is and one is not
/// a plain 0 or 1.
fn enabled(levels: [Level; 2]) -> Option<bool> {
    match levels.map(Level::bit) {
        [Some(true), _] | [_, Some(true)] => Some(false),
        [Some(false), Some(false)] => Some(true),
        _ => None,
    }
}

/// Put a 74HC540 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let delays = buffer::Timing::same(timing.propagation, timing.enable, timing.disable);
    let oe = pins.oe.map(|net| In::new(sim, net));
    for ((a, y), name) in pins.a.into_iter().zip(pins.y).zip(Y) {
        let output = Out::delayed(sim, y, timing.propagation, RESISTANCES).push_pull(sim, name);
        inverting_buffer(sim, In::new(sim, a), oe, enabled, output, delays);
    }
}

/// The pins of the SN74HC540's DW, N, NS and PW packages: 20, with VCC on
/// 20 and GND on 10.
pub const PACKAGE: Package = Package::dip(20);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        oe: [1, 19].map(&pin),
        a: [2, 3, 4, 5, 6, 7, 8, 9].map(&pin),
        y: [18, 17, 16, 15, 14, 13, 12, 11].map(&pin),
    }
}

#[cfg(test)]
mod tests;
