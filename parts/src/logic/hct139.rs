//! The 74HCT139: two 2-to-4 line decoders, each with an enable input.
//!
//! Written from Texas Instruments' CDx4HC139 datasheet, SCHS148D, revised
//! October 2003, which covers the CD74HCT139, by page, as it has no section
//! numbers. Other makers' parts behave the same, with their own timing.
//!
//! In each decoder, while E̅ is low, the output that A1 and A0 name is low,
//! and the others are high. While E̅ is high, every output is high,
//! whatever A1 and A0 do (page 2, truth table). The two decoders are
//! "independent" (page 1) and share nothing but the supply.
//!
//! As with a [`gate`](crate::gate::gate), an output is driven to a level
//! nobody knows while an input it depends on is not a plain 0 or 1: E̅, or
//! A1 or A0 while E̅ is low.
//!
//! # Timing
//!
//! The outputs follow the select and enable inputs after the delays of the
//! switching specifications (page 5), which give tPLH and tPHL as one
//! figure.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::outputs::CD74_STANDARD;
use super::supply::HCT;
use crate::decoder::{Enable, Input, decoder};
use crate::description::{Add, Column, Description};

/// The nets of one decoder's pins, by the names of the datasheet's page 1
/// without the decoder's number.
#[derive(Clone, Copy, Debug)]
pub struct Decoder {
    /// A0 and A1, A0 the least significant.
    pub select: [NetId; 2],
    /// E̅, active low.
    pub e: NetId,
    /// Y0 to Y3, active low.
    pub y: [NetId; 4],
}

/// The propagation delays, tPLH and tPHL, from the datasheet's switching
/// specifications for the HCT types (page 5).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From A0 or A1 to any output.
    pub select_to_y: Time,
    /// From E̅ to any output.
    pub enable_to_y: Time,
}

impl Timing {
    /// Typical, at VCC = 5 V, 25 °C and a load of 15 pF.
    pub const TYPICAL_5V: Timing =
        Timing { select_to_y: Time::from_ns(14), enable_to_y: Time::from_ns(14) };

    /// The maximum at 25 °C, at VCC = 4.5 V and a load of 50 pF.
    pub const MAX_25C_4V5: Timing =
        Timing { select_to_y: Time::from_ns(34), enable_to_y: Time::from_ns(34) };

    /// The maximum over −40 °C to 85 °C, at VCC = 4.5 V and a load of
    /// 50 pF.
    pub const MAX_85C_4V5: Timing =
        Timing { select_to_y: Time::from_ns(43), enable_to_y: Time::from_ns(43) };

    /// The maximum over −55 °C to 125 °C, at VCC = 4.5 V and a load of
    /// 50 pF.
    pub const MAX_125C_4V5: Timing =
        Timing { select_to_y: Time::from_ns(51), enable_to_y: Time::from_ns(51) };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing { select_to_y: time("tPLH,tPHL(A-Y)"), enable_to_y: time("tPLH,tPHL(E-Y)") }
    }
}

/// What contention findings name each decoder's outputs by.
const Y: [[&str; 4]; 2] = [["1Y0", "1Y1", "1Y2", "1Y3"], ["2Y0", "2Y1", "2Y2", "2Y3"]];

/// Put a 74HCT139 on the board, with decoders 1 and 2 on `decoders`.
pub fn add(sim: &mut Builder, decoders: [Decoder; 2], timing: Timing) {
    let through = CD74_STANDARD.of(sim);
    for (pins, names) in decoders.into_iter().zip(Y) {
        let select = pins.select.map(|net| In::new(sim, net));
        let enables = [Enable { input: In::new(sim, pins.e), active: false }];
        let mut names = names.into_iter();
        let outputs = pins.y.map(|net| {
            let name = names.next().expect("a name for each output");
            Out::delayed(sim, net, timing.select_to_y, &through).push_pull(sim, name)
        });
        decoder(sim, select, enables, outputs, move |input, _, _| match input {
            Input::Select(_) => timing.select_to_y,
            Input::Enable(_) => timing.enable_to_y,
        });
    }
}

/// The CD74HCT139's delays: typical at VCC = 5 V, 25 °C and 15 pF, and at most
/// at VCC = 4.5 V and 50 pF over −40 °C to 85 °C.
pub const CD74_4V5: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_85C_4V5;
    Table {
        rows: &[
            Row::delay("tPLH,tPHL(A-Y)", TYPICAL.select_to_y, MAX.select_to_y),
            Row::delay("tPLH,tPHL(E-Y)", TYPICAL.enable_to_y, MAX.enable_to_y),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    add(sim, pinout(pin), Timing::of(parameters, sim));
    None
};

/// TI's CD74HCT139, from pages 1, 3 and 5 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static CD74HCT139: Description = Description {
    names: &[("CD74HCT139E", "N16"), ("CD74HCT139M", "D16")],
    pins: &[
        "1E", "1A0", "1A1", "1Y0", "1Y1", "1Y2", "1Y3", "GND", "2Y3", "2Y2", "2Y1", "2Y0", "2A1",
        "2A0", "2E", "VCC",
    ],
    supply: Some(HCT),
    outputs: &[&CD74_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SCHS148",
        "D",
        "CD54HC139, CD74HC139, CD54HCT139, CD74HCT139 dual 2- to 4-line decoders/demultiplexers, datasheet",
        "https://www.ti.com/lit/ds/symlink/cd74hct139.pdf",
    )],
    symbols: &[
        ("tPLH,tPHL(A-Y)", "Delay from A0 or A1 to Y"),
        ("tPLH,tPHL(E-Y)", "Delay from E to Y"),
    ],
    columns: &[Column { from: Voltage::from_mv(4500), parameters: CD74_4V5, add: ADD }],
};

/// The nets of the chip's pins, from the net on each pin of [`CD74HCT139`] by
/// name: decoder 1, then decoder 2.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> [Decoder; 2] {
    [
        Decoder { select: ["1A0", "1A1"].map(pin), e: pin("1E"), y: Y[0].map(pin) },
        Decoder { select: ["2A0", "2A1"].map(pin), e: pin("2E"), y: Y[1].map(pin) },
    ]
}

#[cfg(test)]
mod tests;
