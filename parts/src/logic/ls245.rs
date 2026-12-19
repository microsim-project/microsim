//! The 74LS245: an octal bus transceiver with 3-state outputs.
//!
//! Written from Texas Instruments' SN54LS245/SN74LS245 datasheet, SDLS146B.
//! Other makers' parts behave the same, with their own timing.
//!
//! While OE is low, DIR high passes the A bus to the B bus, and DIR low
//! passes the B bus to the A bus. While OE is high, the buses are isolated:
//! both sides are in the high-impedance state (section 9.4 and table 1).
//!
//! The outputs drive both levels: while a side drives its bus, another
//! driver that drives the bus too is a
//! [`Contention`](microsim_core::FindingKind::Contention) finding. While OE
//! or DIR is not a plain 0 or 1, a side that may be driving is driven to a
//! level nobody knows, unless the other input rules it out. That includes
//! an open input: section 12.1 says that "inputs must not be left
//! floating". The hysteresis on the bus inputs (section 9.3.3) is not
//! modelled, as levels are digital.
//!
//! The datasheet gives no timing for DIR. A change of DIR while OE is low
//! turns one side off and the other on, and the model takes the disable
//! and enable times from OE for them.

use microsim_core::sim::net::{Level, NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::buffer::{self, Disable, buffer};
use microsim_logic::package::Package;
use microsim_logic::{Delays, In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets the chip's pins are on, by the names of the datasheet's
/// section 6.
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
/// 7.6, at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, from A or B to B or A.
    pub propagation: Delays,
    /// tPZH and tPZL, from OE to A or B high or low.
    pub enable: Delays,
    /// tPHZ, from OE to A or B leaving high.
    pub disable_from_high: Time,
    /// tPLZ, from OE to A or B leaving low.
    pub disable_from_low: Time,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing = Timing {
        propagation: Delays::ns(8, 8),
        enable: Delays::ns(25, 27),
        disable_from_high: Time::from_ns(15),
        disable_from_low: Time::from_ns(15),
    };

    /// The maximum.
    pub const MAX_5V: Timing = Timing {
        propagation: Delays::ns(12, 12),
        enable: Delays::ns(40, 40),
        disable_from_high: Time::from_ns(28),
        disable_from_low: Time::from_ns(25),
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

/// Put a 74LS245 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let delays = buffer::Timing {
        propagation: timing.propagation,
        enable: timing.enable,
        disable: Disable { from_high: timing.disable_from_high, from_low: timing.disable_from_low },
    };
    let controls = [In::new(sim, pins.oe), In::new(sim, pins.dir)];
    for channel in 0..8 {
        let (a, b) = (pins.a[channel], pins.b[channel]);
        let to_b = Out::delayed(sim, b, Time::ZERO, RESISTANCES).push_pull(sim, B[channel]);
        buffer(sim, In::new(sim, a), controls, |levels| enabled(levels, true), to_b, delays);
        let to_a = Out::delayed(sim, a, Time::ZERO, RESISTANCES).push_pull(sim, A[channel]);
        buffer(sim, In::new(sim, b), controls, |levels| enabled(levels, false), to_a, delays);
    }
}

/// The pins of the SN74LS245's DB, DW, N and NS packages: 20, with VCC on 20
/// and GND on 10.
pub const PACKAGE: Package = Package::dip(20);

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        dir: pin(1),
        oe: pin(19),
        a: [2, 3, 4, 5, 6, 7, 8, 9].map(&pin),
        b: [18, 17, 16, 15, 14, 13, 12, 11].map(&pin),
    }
}

#[cfg(test)]
mod tests;
