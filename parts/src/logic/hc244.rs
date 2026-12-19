//! The 74HC244: eight buffers with 3-state outputs, in two banks of four.
//!
//! Written from Texas Instruments' SNx4HC244 datasheet, SCLS130 rev I.
//! Other makers' parts behave the same, with their own timing.
//!
//! In each bank, Y shows A while OE is low, and every output is in the
//! high-impedance state while OE is high (section 7.1 and table 7-1).
//!
//! The outputs are push-pull: while one drives its net, another driver
//! that drives the net too is a
//! [`Contention`](microsim_core::FindingKind::Contention) finding. While OE
//! floats or is at a level nobody knows, the bank's outputs are driven to
//! a level nobody knows, so a bus they share is contended. Section 7.1
//! asks for a pull-up on OE, to keep the outputs off the bus during power
//! up. While an enabled output's A is not a plain 0 or 1, as with a
//! [`gate`](microsim_logic::gate), the output is driven to a level nobody knows.

use microsim_core::sim::net::{Level, NetId, Resistances};
use microsim_core::sim::{Builder, Time};

use microsim_logic::buffer::{self, buffer};
use microsim_logic::{In, Out};

/// The resistances through which the model's drivers drive their nets.
// TODO: the values from the datasheet.
const RESISTANCES: Resistances = Resistances::PLACEHOLDER;

/// The nets of one bank's pins, by the names of the datasheet's section 4
/// without the bank's number.
#[derive(Clone, Copy, Debug)]
pub struct Bank {
    /// OE, active low.
    pub oe: NetId,
    /// A1 to A4.
    pub a: [NetId; 4],
    /// Y1 to Y4.
    pub y: [NetId; 4],
}

/// Propagation, enable and disable times, from the datasheet's sections
/// 5.9 and 5.10.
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
    /// Typical, at VCC = 4.5 V, 25 °C and a 50 pF load.
    pub const TYPICAL_4V5: Timing = Timing {
        propagation: Time::from_ns(13),
        enable: Time::from_ns(15),
        disable: Time::from_ns(15),
    };

    /// The maximum over −40 °C to 85 °C, at VCC = 4.5 V and a 50 pF load.
    pub const MAX_SN74_4V5: Timing = Timing {
        propagation: Time::from_ns(29),
        enable: Time::from_ns(38),
        disable: Time::from_ns(38),
    };
}

/// What contention findings name the outputs by.
const Y: [[&str; 4]; 2] = [["1Y1", "1Y2", "1Y3", "1Y4"], ["2Y1", "2Y2", "2Y3", "2Y4"]];

/// Put a 74HC244 on the board: bank 1, then bank 2.
pub fn add(sim: &mut Builder, banks: [Bank; 2], timing: Timing) {
    let delays = buffer::Timing::same(timing.propagation, timing.enable, timing.disable);
    for (bank, names) in banks.into_iter().zip(Y) {
        let oe = In::new(sim, bank.oe);
        for ((a, y), name) in bank.a.into_iter().zip(bank.y).zip(names) {
            let output = Out::delayed(sim, y, timing.propagation, RESISTANCES).push_pull(sim, name);
            let enabled = |[oe]: [Level; 1]| oe.bit().map(|high| !high);
            buffer(sim, In::new(sim, a), [oe], enabled, output, delays);
        }
    }
}

#[cfg(test)]
mod tests;
