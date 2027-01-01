//! The 74LS139: two 2-to-4 line decoders, each with an enable input.
//!
//! Written from Texas Instruments' SN54LS139A/SN74LS139A datasheet,
//! SDLS013A, revised March 1988, a scan. Other makers' parts behave the
//! same, with their own timing.
//!
//! In each decoder, while G is low, the output that B and A name is low,
//! and the others are high. While G is high, every output is high, whatever
//! B and A do (page 1, function table). The two decoders share nothing but
//! the supply.
//!
//! As with a [`gate`](crate::gate::gate), an output is driven to a level nobody
//! knows while an input it depends on is not a plain 0 or 1: G, or B or A
//! while G is low. That includes an open input: TTL inputs left open tend
//! to read high, but the datasheet gives them no level.
//!
//! # Timing
//!
//! The datasheet gives the delays by the levels of logic between an input
//! and an output (page 3), and its logic diagram shows which path has which
//! (page 2). Each select input is inverted once for the outputs that decode
//! it as 0, two levels, and twice for those that decode it as 1, three
//! levels. G reaches the outputs through two levels. When several inputs
//! change at once, an output follows after the longest of their delays.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{Delays, In, Out};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::outputs::LS_STANDARD;
use super::supply::LS;
use crate::decoder::{Enable, Input, decoder};
use crate::description::{Add, Column, Description};

/// The nets of one decoder's pins, by the names of the datasheet's page 1
/// without the decoder's number.
#[derive(Clone, Copy, Debug)]
pub struct Decoder {
    /// A and B, A the least significant.
    pub select: [NetId; 2],
    /// G, active low.
    pub g: NetId,
    /// Y0 to Y3, active low.
    pub y: [NetId; 4],
}

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From A or B to an output that decodes it as 0: two levels.
    pub select_2: Delays,
    /// From A or B to an output that decodes it as 1: three levels.
    pub select_3: Delays,
    /// From G: two levels.
    pub enable: Delays,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing = Timing {
        select_2: Delays::ns(13, 22),
        select_3: Delays::ns(18, 25),
        enable: Delays::ns(16, 21),
    };

    /// The maximum.
    pub const MAX_5V: Timing = Timing {
        select_2: Delays::ns(20, 33),
        select_3: Delays::ns(29, 38),
        enable: Delays::ns(24, 32),
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing {
            select_2: Delays { rise: time("tPLH(A,B-Y,2)"), fall: time("tPHL(A,B-Y,2)") },
            select_3: Delays { rise: time("tPLH(A,B-Y,3)"), fall: time("tPHL(A,B-Y,3)") },
            enable: Delays { rise: time("tPLH(G-Y)"), fall: time("tPHL(G-Y)") },
        }
    }
}

/// What contention findings name each decoder's outputs by.
const Y: [[&str; 4]; 2] = [["1Y0", "1Y1", "1Y2", "1Y3"], ["2Y0", "2Y1", "2Y2", "2Y3"]];

/// Put a 74LS139 on the board, with decoders 1 and 2 on `decoders`.
pub fn add(sim: &mut Builder, decoders: [Decoder; 2], timing: Timing) {
    let through = LS_STANDARD.of(sim);
    for (pins, names) in decoders.into_iter().zip(Y) {
        let select = pins.select.map(|net| In::new(sim, net));
        let enables = [Enable { input: In::new(sim, pins.g), active: false }];
        let mut names = names.into_iter();
        let outputs = pins.y.map(|net| {
            let name = names.next().expect("a name for each output");
            Out::delayed(sim, net, Time::ZERO, &through).push_pull(sim, name)
        });
        decoder(sim, select, enables, outputs, move |input, output, drive| {
            let delays = match input {
                Input::Select(bit) if output >> bit & 1 == 0 => timing.select_2,
                Input::Select(_) => timing.select_3,
                Input::Enable(_) => timing.enable,
            };
            delays.to(drive)
        });
    }
}

/// The SN74LS139A's delays, typical and at most, at VCC = 5 V and 25 °C. A
/// symbol for the select inputs ends with the levels of delay.
pub const TABLE: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_5V;
    Table {
        rows: &[
            Row::delay("tPLH(A,B-Y,2)", TYPICAL.select_2.rise, MAX.select_2.rise),
            Row::delay("tPHL(A,B-Y,2)", TYPICAL.select_2.fall, MAX.select_2.fall),
            Row::delay("tPLH(A,B-Y,3)", TYPICAL.select_3.rise, MAX.select_3.rise),
            Row::delay("tPHL(A,B-Y,3)", TYPICAL.select_3.fall, MAX.select_3.fall),
            Row::delay("tPLH(G-Y)", TYPICAL.enable.rise, MAX.enable.rise),
            Row::delay("tPHL(G-Y)", TYPICAL.enable.fall, MAX.enable.fall),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    add(sim, pinout(pin), Timing::of(parameters, sim));
    None
};

/// TI's SN74LS139A, from pages 1 and 3 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS139A: Description = Description {
    names: &[("SN74LS139AD", "D16"), ("SN74LS139AN", "N16"), ("SN74LS139ANS", "NS16")],
    pins: &[
        "1G", "1A", "1B", "1Y0", "1Y1", "1Y2", "1Y3", "GND", "2Y3", "2Y2", "2Y1", "2Y0", "2B",
        "2A", "2G", "VCC",
    ],
    supply: Some(LS),
    outputs: &[&LS_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SDLS013",
        "A",
        "SN54LS139A, SN54S139, SN74LS139A, SN74S139A dual 2-line to 4-line decoders/demultiplexers, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls139a.pdf",
    )],
    symbols: &[
        ("tPLH(A,B-Y,2)", "Delay from A or B to Y rising, through 2 levels of logic"),
        ("tPHL(A,B-Y,2)", "Delay from A or B to Y falling, through 2 levels of logic"),
        ("tPLH(A,B-Y,3)", "Delay from A or B to Y rising, through 3 levels of logic"),
        ("tPHL(A,B-Y,3)", "Delay from A or B to Y falling, through 3 levels of logic"),
        ("tPLH(G-Y)", "Delay from G to Y rising"),
        ("tPHL(G-Y)", "Delay from G to Y falling"),
    ],
    columns: &[Column { from: Voltage::from_mv(4750), parameters: TABLE, add: ADD }],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74LS139A`] by
/// name: decoder 1, then decoder 2.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> [Decoder; 2] {
    [
        Decoder { select: ["1A", "1B"].map(pin), g: pin("1G"), y: Y[0].map(pin) },
        Decoder { select: ["2A", "2B"].map(pin), g: pin("2G"), y: Y[1].map(pin) },
    ]
}

#[cfg(test)]
mod tests;
