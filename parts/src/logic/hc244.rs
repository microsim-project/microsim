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
//! [`gate`](crate::gate::gate), the output is driven to a level nobody knows.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::outputs::HC_BUS;
use super::supply::HC;
use crate::buffer::{self, buffer};
use crate::description::{Add, Column, Description};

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

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing { propagation: time("tpd"), enable: time("ten"), disable: time("tdis") }
    }
}

/// What contention findings name the outputs by.
const Y: [[&str; 4]; 2] = [["1Y1", "1Y2", "1Y3", "1Y4"], ["2Y1", "2Y2", "2Y3", "2Y4"]];

/// Put a 74HC244 on the board: bank 1, then bank 2.
pub fn add(sim: &mut Builder, banks: [Bank; 2], timing: Timing) {
    let through = HC_BUS.of(sim);
    let delays = buffer::Timing::same(timing.propagation, timing.enable, timing.disable);
    for (bank, names) in banks.into_iter().zip(Y) {
        let oe = In::new(sim, bank.oe);
        for ((a, y), name) in bank.a.into_iter().zip(bank.y).zip(names) {
            let output = Out::delayed(sim, y, timing.propagation, &through).push_pull(sim, name);
            let enabled = |[oe]: [Level; 1]| oe.bit().map(|high| !high);
            buffer(sim, In::new(sim, a), [oe], enabled, output, delays);
        }
    }
}

/// The SN74HC244's delays at VCC = 2 V: typical at 25 °C, and at most over −40
/// °C to 85 °C.
pub const SN74_2V: Table = Table {
    rows: &[
        Row::delay("tpd", Time::from_ns(40), Time::from_ns(145)),
        Row::delay("ten", Time::from_ns(75), Time::from_ns(190)),
        Row::delay("tdis", Time::from_ns(75), Time::from_ns(190)),
    ],
};

/// The SN74HC244's delays at VCC = 4.5 V: typical at 25 °C, and at most over
/// −40 °C to 85 °C.
pub const SN74_4V5: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_4V5;
    const MAX: Timing = Timing::MAX_SN74_4V5;
    Table {
        rows: &[
            Row::delay("tpd", TYPICAL.propagation, MAX.propagation),
            Row::delay("ten", TYPICAL.enable, MAX.enable),
            Row::delay("tdis", TYPICAL.disable, MAX.disable),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    add(sim, pinout(pin), Timing::of(parameters, sim));
    None
};

/// TI's SN74HC244, from sections 4, 5.3, 5.9 and 5.10 of its datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HC244: Description = Description {
    names: &[
        ("SN74HC244DB", "DB20"),
        ("SN74HC244DW", "DW20"),
        ("SN74HC244N", "N20"),
        ("SN74HC244NS", "NS20"),
        ("SN74HC244PW", "PW20"),
    ],
    pins: &[
        "1OE", "1A1", "2Y4", "1A2", "2Y3", "1A3", "2Y2", "1A4", "2Y1", "GND", "2A1", "1Y4", "2A2",
        "1Y3", "2A3", "1Y2", "2A4", "1Y1", "2OE", "VCC",
    ],
    supply: Some(HC),
    outputs: &[&HC_BUS],
    contents: None,
    documents: &[Document::new(
        "SCLS130",
        "I",
        "SNx4HC244 octal buffers and line drivers with 3-state outputs, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hc244.pdf",
    )],
    symbols: &[
        ("tpd", "Delay from A to Y"),
        ("ten", "Delay from OE to Y driven"),
        ("tdis", "Delay from OE to Y released"),
    ],
    columns: &[
        Column { from: Voltage::from_volts(2), parameters: SN74_2V, add: ADD },
        Column { from: Voltage::from_mv(4500), parameters: SN74_4V5, add: ADD },
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74HC244`] by
/// name: bank 1, then bank 2.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> [Bank; 2] {
    [
        Bank { oe: pin("1OE"), a: ["1A1", "1A2", "1A3", "1A4"].map(pin), y: Y[0].map(pin) },
        Bank { oe: pin("2OE"), a: ["2A1", "2A2", "2A3", "2A4"].map(pin), y: Y[1].map(pin) },
    ]
}

#[cfg(test)]
mod tests;
