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
//! [`gate`](crate::gate::gate), the output is driven to a level nobody
//! knows. Section 9.1 says that inputs "must not ever be left floating".

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::outputs::HC_BUS;
use super::supply::HC;
use crate::buffer::{self, inverting_buffer};
use crate::description::{Add, Column, Description};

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

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing { propagation: time("tpd"), enable: time("ten"), disable: time("tdis") }
    }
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
    let through = HC_BUS.of(sim);
    let delays = buffer::Timing::same(timing.propagation, timing.enable, timing.disable);
    let oe = pins.oe.map(|net| In::new(sim, net));
    for ((a, y), name) in pins.a.into_iter().zip(pins.y).zip(Y) {
        let output = Out::delayed(sim, y, timing.propagation, &through).push_pull(sim, name);
        inverting_buffer(sim, In::new(sim, a), oe, enabled, output, delays);
    }
}

/// The SN74HC540's delays at VCC = 2 V: typical at 25 °C, and at most over −40
/// °C to 85 °C.
pub const SN74_2V: Table = Table {
    rows: &[
        Row::delay("tpd", Time::from_ns(35), Time::from_ns(125)),
        Row::delay("ten", Time::from_ns(75), Time::from_ns(188)),
        Row::delay("tdis", Time::from_ns(40), Time::from_ns(188)),
    ],
};

/// The SN74HC540's delays at VCC = 4.5 V: typical at 25 °C, and at most over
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

/// TI's SN74HC540, from sections 4, 5.2 and 5.5 of its datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HC540: Description = Description {
    names: &[
        ("SN74HC540DW", "DW20"),
        ("SN74HC540N", "N20"),
        ("SN74HC540NS", "NS20"),
        ("SN74HC540PW", "PW20"),
    ],
    pins: &[
        "OE1", "A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8", "GND", "Y8", "Y7", "Y6", "Y5", "Y4",
        "Y3", "Y2", "Y1", "OE2", "VCC",
    ],
    supply: Some(HC),
    outputs: &[&HC_BUS],
    contents: None,
    documents: &[Document::new(
        "SCLS007",
        "F",
        "SN54HC540, SN74HC540 octal buffers and line drivers with 3-state outputs, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hc540.pdf",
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

/// The nets of the chip's pins, from the net on each pin of [`SN74HC540`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        oe: ["OE1", "OE2"].map(pin),
        a: ["A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8"].map(pin),
        y: Y.map(pin),
    }
}

#[cfg(test)]
mod tests;
