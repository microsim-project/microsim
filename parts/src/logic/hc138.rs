//! The 74HC138: a 3-to-8 line decoder with three enable inputs.
//!
//! Written from Texas Instruments' SNx4HC138 datasheet, SCLS107 rev G.
//! Other makers' parts behave the same, with their own timing.
//!
//! While G1 is high and G2A and G2B are low, the output that C, B and A
//! name is low, and the others are high. While any enable is inactive,
//! every output is high, whatever the select inputs do (table 8-1).
//!
//! As with a [`gate`](crate::gate::gate), an output is driven to a level nobody
//! knows while an input it depends on is not a plain 0 or 1: a select or
//! enable input, unless another enable is inactive.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::outputs::HC_STANDARD;
use super::supply::HC;
use crate::decoder::{Enable, Input, decoder};
use crate::description::{Add, Column, Description};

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

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing { select_to_y: time("tpd(A,B,C-Y)"), enable_to_y: time("tpd(G1,G2A,G2B-Y)") }
    }
}

/// What contention findings name the outputs by.
const Y: [&str; 8] = ["Y0", "Y1", "Y2", "Y3", "Y4", "Y5", "Y6", "Y7"];

/// Put a 74HC138 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = HC_STANDARD.of(sim);
    let select = pins.select.map(|net| In::new(sim, net));
    let enable = |net, active| Enable { input: In::new(sim, net), active };
    let enables = [enable(pins.g1, true), enable(pins.g2a, false), enable(pins.g2b, false)];
    let mut names = Y.into_iter();
    let outputs = pins.y.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, timing.select_to_y, &through).push_pull(sim, name)
    });
    decoder(sim, select, enables, outputs, move |input, _, _| match input {
        Input::Select(_) => timing.select_to_y,
        Input::Enable(_) => timing.enable_to_y,
    });
}

/// The SN74HC138's delays at VCC = 2 V: typical at 25 °C, and at most over −40
/// °C to 85 °C.
pub const SN74_2V: Table = Table {
    rows: &[
        Row::delay("tpd(A,B,C-Y)", Time::from_ns(67), Time::from_ns(225)),
        Row::delay("tpd(G1,G2A,G2B-Y)", Time::from_ns(66), Time::from_ns(195)),
    ],
};

/// The SN74HC138's delays at VCC = 4.5 V: typical at 25 °C, and at most over
/// −40 °C to 85 °C.
pub const SN74_4V5: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_4V5;
    const MAX: Timing = Timing::MAX_SN74_4V5;
    Table {
        rows: &[
            Row::delay("tpd(A,B,C-Y)", TYPICAL.select_to_y, MAX.select_to_y),
            Row::delay("tpd(G1,G2A,G2B-Y)", TYPICAL.enable_to_y, MAX.enable_to_y),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    add(sim, pinout(pin), Timing::of(parameters, sim));
    None
};

/// TI's SN74HC138, from sections 5, 6.3, 6.9 and 6.10 of its datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HC138: Description = Description {
    names: &[
        ("SN74HC138D", "D16"),
        ("SN74HC138DB", "DB16"),
        ("SN74HC138N", "N16"),
        ("SN74HC138NS", "NS16"),
        ("SN74HC138PW", "PW16"),
    ],
    pins: &[
        "A", "B", "C", "G2A", "G2B", "G1", "Y7", "GND", "Y6", "Y5", "Y4", "Y3", "Y2", "Y1", "Y0",
        "VCC",
    ],
    supply: Some(HC),
    outputs: &[&HC_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SCLS107",
        "G",
        "SNx4HC138 3-line to 8-line decoders/demultiplexers, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hc138.pdf",
    )],
    symbols: &[
        ("tpd(A,B,C-Y)", "Delay from A, B or C to Y"),
        ("tpd(G1,G2A,G2B-Y)", "Delay from G1, G2A or G2B to Y"),
    ],
    columns: &[
        Column { from: Voltage::from_volts(2), parameters: SN74_2V, add: ADD },
        Column { from: Voltage::from_mv(4500), parameters: SN74_4V5, add: ADD },
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74HC138`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        select: ["A", "B", "C"].map(pin),
        g1: pin("G1"),
        g2a: pin("G2A"),
        g2b: pin("G2B"),
        y: Y.map(pin),
    }
}

#[cfg(test)]
mod tests;
