//! The 74HC153: two 4-to-1 data selectors, with a common select and a
//! strobe each.
//!
//! Written from Texas Instruments' SNx4HC153 datasheet, SCLS112 rev E.
//! Other makers' parts behave the same, with their own timing.
//!
//! While a section's strobe G is high, its Y is low, whatever the other
//! inputs do. While G is low, Y shows the data input C0 to C3 that B and A
//! select, B the high bit, whatever the other data inputs do (section 7.3).
//! A and B are common to both sections.
//!
//! As with a [`gate`](microsim_logic::gate), an output is driven to a level
//! nobody knows while an input it depends on is not a plain 0 or 1: G, or A
//! or B while G is low, or the data input they select. The function table
//! gives no level for an A or B that is neither, even where the data inputs
//! it could select agree. That includes an open input: section 9.1 says that
//! inputs "must not ever be left floating".
//!
//! # Timing
//!
//! Each output follows a change of a data input, of G or of A or B after
//! tpd from that input (section 5.5). When several inputs change at once,
//! it follows after the longest of their delays. The datasheet gives tpd as
//! the longer of tPLH and tPHL (section 6), so rising and falling outputs
//! take the same time.

use microsim_core::sim::net::{NetId, Resistances};
use microsim_core::sim::{Builder, Time, first};

use microsim_logic::bits::drive;
use microsim_logic::package::Package;
use microsim_logic::{In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets of one section's pins, by the names of the datasheet's section
/// 4 without the section's number.
#[derive(Clone, Copy, Debug)]
pub struct Section {
    /// G, the strobe, active low.
    pub g: NetId,
    /// C0 to C3, the data inputs.
    pub c: [NetId; 4],
    pub y: NetId,
}

/// The nets the chip's pins are on, by the names of the datasheet's
/// section 4.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A, the low bit of the select common to both sections.
    pub a: NetId,
    /// B, the high bit.
    pub b: NetId,
    /// Sections 1 and 2.
    pub sections: [Section; 2],
}

/// The propagation delays, from the datasheet's section 5.5, with a load of
/// 50 pF.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, from A or B to Y.
    pub select: Time,
    /// tpd, from a data input C to Y.
    pub data: Time,
    /// tpd, from G to Y.
    pub strobe: Time,
}

impl Timing {
    /// Typical, at VCC = 4.5 V and 25 °C.
    pub const TYPICAL_4V5: Timing =
        Timing { select: Time::from_ns(21), data: Time::from_ns(17), strobe: Time::from_ns(11) };

    /// The SN74HC153's maximum over −40 °C to 85 °C, at VCC = 4.5 V.
    pub const MAX_SN74_4V5: Timing =
        Timing { select: Time::from_ns(38), data: Time::from_ns(35), strobe: Time::from_ns(24) };
}

/// What contention findings name the outputs by.
const Y: [&str; 2] = ["1Y", "2Y"];

/// What a section shows on Y, from G, B and A, and C0 to C3, if anyone
/// knows.
fn select(g: Option<bool>, b: Option<bool>, a: Option<bool>, c: [Option<bool>; 4]) -> Option<bool> {
    match (g, b, a) {
        (Some(true), _, _) => Some(false),
        (Some(false), Some(b), Some(a)) => c[usize::from(b) * 2 + usize::from(a)],
        _ => None,
    }
}

/// Put a 74HC153 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let a = In::new(sim, pins.a);
    let b = In::new(sim, pins.b);
    for (section, name) in pins.sections.into_iter().zip(Y) {
        let g = In::new(sim, section.g);
        let c = section.c.map(|net| In::new(sim, net));
        let mut output = Out::delayed(sim, section.y, Time::ZERO, RESISTANCES).push_pull(sim, name);
        sim.spawn(move |cx| async move {
            loop {
                let shown = drive(select(g.bit(), b.bit(), a.bit(), c.map(In::bit)));
                let inputs = [(g, timing.strobe), (a, timing.select), (b, timing.select)]
                    .into_iter()
                    .chain(c.map(|input| (input, timing.data)));
                let delay = inputs
                    .filter(|(input, _)| input.changed_at() == cx.now())
                    .map(|(_, delay)| delay)
                    .max();
                output.drive_after(shown, delay.unwrap_or(Time::ZERO));
                first([g, a, b].into_iter().chain(c).map(In::changed)).await;
            }
        });
    }
}

/// The pins of the SN74HC153's J, W, D, N, NS and PW packages: 16, with
/// VCC on 16 and GND on 8.
pub const PACKAGE: Package = Package::dip(16);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        a: pin(14),
        b: pin(2),
        sections: [
            Section { g: pin(1), c: [6, 5, 4, 3].map(&pin), y: pin(7) },
            Section { g: pin(15), c: [10, 11, 12, 13].map(&pin), y: pin(9) },
        ],
    }
}

#[cfg(test)]
mod tests;
