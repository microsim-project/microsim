//! The 74HC245: an octal bus transceiver with 3-state outputs.
//!
//! Written from Texas Instruments' SNx4HC245 datasheet, SCLS131 rev F.
//! Other makers' parts behave the same, with their own timing.
//!
//! While OE is low, DIR high passes the A bus to the B bus, and DIR low
//! passes the B bus to the A bus. While OE is high, the buses are isolated:
//! both sides are in the high-impedance state (section 8.1 and table 8-1).
//!
//! The outputs are push-pull: while a side drives its bus, another driver
//! that drives the bus too is a
//! [`Contention`](microsim_core::FindingKind::Contention) finding, as
//! section 9.2.1 warns. While OE or DIR is not a plain 0 or 1, a side that
//! may be driving is driven to a level nobody knows, unless the other
//! input rules it out. Section 8.1 asks for a pull-up on OE, to keep both
//! sides off their buses during power up.
//!
//! The datasheet gives no timing for DIR. A change of DIR while OE is low
//! turns one side off and the other on, and the model takes the disable
//! and enable times from OE for them.

use microsim_core::sim::net::{Level, NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::buffer::{self, buffer};
use microsim_logic::{In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets the chip's pins are on, by the names of the datasheet's
/// section 5.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// DIR: high for A to B.
    pub dir: NetId,
    /// OE, active low.
    pub oe: NetId,
    /// A1 to A8.
    pub a: [NetId; 8],
    /// B1 to B8.
    pub b: [NetId; 8],
}

/// Propagation, enable and disable times, from the datasheet's section
/// 6.6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, from A or B to B or A.
    pub propagation: Time,
    /// ten, from OE to A or B.
    pub enable: Time,
    /// tdis, from OE to A or B.
    pub disable: Time,
}

impl Timing {
    /// Typical, at VCC = 4.5 V, 25 °C and a 50 pF load.
    pub const TYPICAL_4V5: Timing = Timing {
        propagation: Time::from_ns(15),
        enable: Time::from_ns(23),
        disable: Time::from_ns(25),
    };

    /// The SN74HC245's maximum over its temperature range, at VCC = 4.5 V
    /// and a 50 pF load.
    pub const MAX_SN74_4V5: Timing = Timing {
        propagation: Time::from_ns(26),
        enable: Time::from_ns(58),
        disable: Time::from_ns(50),
    };
}

/// What contention findings name the A side by.
const A: [&str; 8] = ["A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8"];

/// What contention findings name the B side by.
const B: [&str; 8] = ["B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8"];

/// Whether the side that DIR at `towards` drives is enabled, with OE and
/// DIR at these levels, if anyone knows.
fn enabled([oe, dir]: [Level; 2], towards: bool) -> Option<bool> {
    match (oe.bit(), dir.bit()) {
        (Some(true), _) => Some(false),
        (_, Some(dir)) if dir != towards => Some(false),
        (Some(false), Some(_)) => Some(true),
        _ => None,
    }
}

/// Put a 74HC245 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let delays = buffer::Timing::same(timing.propagation, timing.enable, timing.disable);
    let controls = [In::new(sim, pins.oe), In::new(sim, pins.dir)];
    for channel in 0..8 {
        let (a, b) = (pins.a[channel], pins.b[channel]);
        let to_b = Out::delayed(sim, b, timing.propagation, RESISTANCES).push_pull(sim, B[channel]);
        buffer(sim, In::new(sim, a), controls, |levels| enabled(levels, true), to_b, delays);
        let to_a = Out::delayed(sim, a, timing.propagation, RESISTANCES).push_pull(sim, A[channel]);
        buffer(sim, In::new(sim, b), controls, |levels| enabled(levels, false), to_a, delays);
    }
}

#[cfg(test)]
mod tests;
