//! The 74LS138: a 3-to-8 line decoder with three enable inputs.
//!
//! Written from Texas Instruments' SN54LS138/SN74LS138 datasheet, SDLS014,
//! revised March 1988, a scan. Other makers' parts behave the same, with
//! their own timing.
//!
//! While G1 is high and G2A and G2B are low, the output that C, B and A
//! name is low, and the others are high. While any enable is inactive,
//! every output is high, whatever the select inputs do (page 2, function
//! table).
//!
//! As with a [`gate`](crate::gate::gate), an output is driven to a level nobody
//! knows while an input it depends on is not a plain 0 or 1: a select or
//! enable input, unless another enable is inactive. That includes an open
//! input: TTL inputs left open tend to read high, but the datasheet gives
//! them no level.
//!
//! # Timing
//!
//! The datasheet gives the delays by the levels of logic between an input
//! and an output (page 4), and its logic diagram shows which path has which
//! (page 2). Each select input is inverted once for the outputs that decode
//! it as 0, two levels, and twice for those that decode it as 1, three
//! levels. G2A and G2B reach the outputs through two levels, and G1 through
//! three, with an inverter of its own. When several inputs change at once,
//! an output follows after the longest of their delays.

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

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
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

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From A, B or C to an output that decodes it as 0: two levels.
    pub select_2: Delays,
    /// From A, B or C to an output that decodes it as 1: three levels.
    pub select_3: Delays,
    /// From G2A or G2B: two levels.
    pub enable_2: Delays,
    /// From G1: three levels.
    pub enable_3: Delays,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing = Timing {
        select_2: Delays::ns(11, 18),
        select_3: Delays::ns(21, 20),
        enable_2: Delays::ns(12, 20),
        enable_3: Delays::ns(14, 13),
    };

    /// The maximum.
    pub const MAX_5V: Timing = Timing {
        select_2: Delays::ns(20, 41),
        select_3: Delays::ns(27, 39),
        enable_2: Delays::ns(18, 32),
        enable_3: Delays::ns(26, 38),
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing {
            select_2: Delays { rise: time("tPLH(A,B,C-Y,2)"), fall: time("tPHL(A,B,C-Y,2)") },
            select_3: Delays { rise: time("tPLH(A,B,C-Y,3)"), fall: time("tPHL(A,B,C-Y,3)") },
            enable_2: Delays { rise: time("tPLH(G2A,G2B-Y)"), fall: time("tPHL(G2A,G2B-Y)") },
            enable_3: Delays { rise: time("tPLH(G1-Y)"), fall: time("tPHL(G1-Y)") },
        }
    }
}

/// What contention findings name the outputs by.
const Y: [&str; 8] = ["Y0", "Y1", "Y2", "Y3", "Y4", "Y5", "Y6", "Y7"];

/// Put a 74LS138 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = LS_STANDARD.of(sim);
    let select = pins.select.map(|net| In::new(sim, net));
    let enable = |net, active| Enable { input: In::new(sim, net), active };
    let enables = [enable(pins.g1, true), enable(pins.g2a, false), enable(pins.g2b, false)];
    let mut names = Y.into_iter();
    let outputs = pins.y.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, Time::ZERO, &through).push_pull(sim, name)
    });
    decoder(sim, select, enables, outputs, move |input, output, drive| {
        let delays = match input {
            Input::Select(bit) if output >> bit & 1 == 0 => timing.select_2,
            Input::Select(_) => timing.select_3,
            // G1.
            Input::Enable(0) => timing.enable_3,
            Input::Enable(_) => timing.enable_2,
        };
        delays.to(drive)
    });
}

/// The SN74LS138's delays, typical and at most, at VCC = 5 V and 25 °C. A
/// symbol for the select inputs ends with the levels of delay.
pub const TABLE: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_5V;
    Table {
        rows: &[
            Row::delay("tPLH(A,B,C-Y,2)", TYPICAL.select_2.rise, MAX.select_2.rise),
            Row::delay("tPHL(A,B,C-Y,2)", TYPICAL.select_2.fall, MAX.select_2.fall),
            Row::delay("tPLH(A,B,C-Y,3)", TYPICAL.select_3.rise, MAX.select_3.rise),
            Row::delay("tPHL(A,B,C-Y,3)", TYPICAL.select_3.fall, MAX.select_3.fall),
            Row::delay("tPLH(G2A,G2B-Y)", TYPICAL.enable_2.rise, MAX.enable_2.rise),
            Row::delay("tPHL(G2A,G2B-Y)", TYPICAL.enable_2.fall, MAX.enable_2.fall),
            Row::delay("tPLH(G1-Y)", TYPICAL.enable_3.rise, MAX.enable_3.rise),
            Row::delay("tPHL(G1-Y)", TYPICAL.enable_3.fall, MAX.enable_3.fall),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    add(sim, pinout(pin), Timing::of(parameters, sim));
    None
};

/// TI's SN74LS138, from pages 1 and 4 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS138: Description = Description {
    names: &[("SN74LS138D", "D16"), ("SN74LS138N", "N16"), ("SN74LS138NS", "NS16")],
    pins: &[
        "A", "B", "C", "G2A", "G2B", "G1", "Y7", "GND", "Y6", "Y5", "Y4", "Y3", "Y2", "Y1", "Y0",
        "VCC",
    ],
    supply: Some(LS),
    outputs: &[&LS_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SDLS014",
        "1988-03",
        "SN54LS138, SN54S138, SN74LS138, SN74S138A 3-line to 8-line decoders/demultiplexers, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls138.pdf",
    )],
    symbols: &[
        ("tPLH(A,B,C-Y,2)", "Delay from A, B or C to Y rising, through 2 levels of logic"),
        ("tPHL(A,B,C-Y,2)", "Delay from A, B or C to Y falling, through 2 levels of logic"),
        ("tPLH(A,B,C-Y,3)", "Delay from A, B or C to Y rising, through 3 levels of logic"),
        ("tPHL(A,B,C-Y,3)", "Delay from A, B or C to Y falling, through 3 levels of logic"),
        ("tPLH(G2A,G2B-Y)", "Delay from G2A or G2B to Y rising"),
        ("tPHL(G2A,G2B-Y)", "Delay from G2A or G2B to Y falling"),
        ("tPLH(G1-Y)", "Delay from G1 to Y rising"),
        ("tPHL(G1-Y)", "Delay from G1 to Y falling"),
    ],
    columns: &[Column { from: Voltage::from_mv(4750), parameters: TABLE, add: ADD }],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74LS138`] by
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
