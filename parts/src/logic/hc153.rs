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
//! As with a [`gate`](crate::gate::gate), an output is driven to a level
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

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time, first};
use microsim_core::units::Voltage;

use super::outputs::HC_BUS;
use super::supply::HC;
use crate::bits::drive;
use crate::description::{Add, Column, Description};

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

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing { select: time("tpd(A,B-Y)"), data: time("tpd(C-Y)"), strobe: time("tpd(G-Y)") }
    }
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
    let through = HC_BUS.of(sim);
    let a = In::new(sim, pins.a);
    let b = In::new(sim, pins.b);
    for (section, name) in pins.sections.into_iter().zip(Y) {
        let g = In::new(sim, section.g);
        let c = section.c.map(|net| In::new(sim, net));
        let output = Out::delayed(sim, section.y, Time::ZERO, &through).push_pull(sim, name);
        sim.powered_spawn(move |cx| {
            let mut output = output.clone();
            async move {
                // A return of the power counts as a change of every input.
                let powered_at = cx.now();
                loop {
                    let shown = drive(select(g.bit(), b.bit(), a.bit(), c.map(In::bit)));
                    let inputs = [(g, timing.strobe), (a, timing.select), (b, timing.select)]
                        .into_iter()
                        .chain(c.map(|input| (input, timing.data)));
                    let delay = inputs
                        .filter(|(input, _)| input.changed_at().max(powered_at) == cx.now())
                        .map(|(_, delay)| delay)
                        .max();
                    output.drive_after(shown, delay.unwrap_or(Time::ZERO));
                    first([g, a, b].into_iter().chain(c).map(In::changed)).await;
                }
            }
        });
    }
}

/// The SN74HC153's delays at VCC = 2 V: typical at 25 °C, and at most over −40
/// °C to 85 °C.
pub const SN74_2V: Table = Table {
    rows: &[
        Row::delay("tpd(A,B-Y)", Time::from_ns(90), Time::from_ns(190)),
        Row::delay("tpd(C-Y)", Time::from_ns(73), Time::from_ns(158)),
        Row::delay("tpd(G-Y)", Time::from_ns(38), Time::from_ns(125)),
    ],
};

/// The SN74HC153's delays at VCC = 4.5 V: typical at 25 °C, and at most over
/// −40 °C to 85 °C.
pub const SN74_4V5: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_4V5;
    const MAX: Timing = Timing::MAX_SN74_4V5;
    Table {
        rows: &[
            Row::delay("tpd(A,B-Y)", TYPICAL.select, MAX.select),
            Row::delay("tpd(C-Y)", TYPICAL.data, MAX.data),
            Row::delay("tpd(G-Y)", TYPICAL.strobe, MAX.strobe),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    add(sim, pinout(pin), Timing::of(parameters, sim));
    None
};

/// TI's SN74HC153, from sections 4, 5.2 and 5.5 of its datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HC153: Description = Description {
    names: &[
        ("SN74HC153D", "D16"),
        ("SN74HC153N", "N16"),
        ("SN74HC153NS", "NS16"),
        ("SN74HC153PW", "PW16"),
    ],
    pins: &[
        "1G", "B", "1C3", "1C2", "1C1", "1C0", "1Y", "GND", "2Y", "2C0", "2C1", "2C2", "2C3", "A",
        "2G", "VCC",
    ],
    supply: Some(HC),
    outputs: &[&HC_BUS],
    contents: None,
    documents: &[Document::new(
        "SCLS112",
        "E",
        "SN54HC153, SN74HC153 dual 4-line to 1-line data selectors/multiplexers, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hc153.pdf",
    )],
    symbols: &[
        ("tpd(A,B-Y)", "Delay from A or B to Y"),
        ("tpd(C-Y)", "Delay from a data input C to Y"),
        ("tpd(G-Y)", "Delay from G to Y"),
    ],
    columns: &[
        Column { from: Voltage::from_volts(2), parameters: SN74_2V, add: ADD },
        Column { from: Voltage::from_mv(4500), parameters: SN74_4V5, add: ADD },
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74HC153`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        a: pin("A"),
        b: pin("B"),
        sections: [
            Section { g: pin("1G"), c: ["1C0", "1C1", "1C2", "1C3"].map(pin), y: pin("1Y") },
            Section { g: pin("2G"), c: ["2C0", "2C1", "2C2", "2C3"].map(pin), y: pin("2Y") },
        ],
    }
}

#[cfg(test)]
mod tests;
