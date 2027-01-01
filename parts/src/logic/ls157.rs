//! The 74LS157: four 2-to-1 data selectors, with a common select and
//! strobe.
//!
//! Written from Texas Instruments' SN54LS157/SN74LS157 datasheet, SDLS058,
//! revised March 1988, a scan. Other makers' parts behave the same, with
//! their own timing.
//!
//! While the strobe G is high, every Y is low, whatever the other inputs
//! do. While G is low, each Y shows its A while A/B is low, and its B
//! while A/B is high, whatever the other data input does (page 1, function
//! table).
//!
//! As with a [`gate`](crate::gate::gate), an output is driven to a level nobody
//! knows while an input it depends on is not a plain 0 or 1: G, or A/B
//! while G is low, or the data input A/B selects. The function table gives
//! no level for an A/B that is neither, even where A and B agree. That
//! includes an open input: TTL inputs left open tend to read high, but the
//! datasheet gives them no level.
//!
//! # Timing
//!
//! Each output follows a change of its data input, of G or of A/B after
//! the delay the datasheet gives from that input (page 5). When several
//! inputs change at once, it follows after the longest of their delays.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{Delays, In, Out};
use microsim_core::sim::net::{Drive, NetId};
use microsim_core::sim::{Builder, Time, first};
use microsim_core::units::Voltage;

use super::outputs::LS_STANDARD;
use super::supply::LS;
use crate::description::{Add, Column, Description};

/// The nets of one selector's pins, by the names of the datasheet's page 1
/// without the selector's number.
#[derive(Clone, Copy, Debug)]
pub struct Selector {
    /// A, shown while A/B is low.
    pub a: NetId,
    /// B, shown while A/B is high.
    pub b: NetId,
    /// Y.
    pub y: NetId,
}

/// The nets the chip's pins are on, by the names of the datasheet's page 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A/B, the select input common to the four selectors.
    pub select: NetId,
    /// G, the strobe, active low.
    pub g: NetId,
    /// Selectors 1 to 4.
    pub selectors: [Selector; 4],
}

/// The propagation delays, from the datasheet's switching characteristics
/// at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// From A or B to Y.
    pub data: Delays,
    /// From G to Y.
    pub strobe: Delays,
    /// From A/B to Y.
    pub select: Delays,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing =
        Timing { data: Delays::ns(9, 9), strobe: Delays::ns(13, 14), select: Delays::ns(15, 18) };

    /// The maximum.
    pub const MAX_5V: Timing =
        Timing { data: Delays::ns(14, 14), strobe: Delays::ns(20, 21), select: Delays::ns(23, 27) };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing {
            data: Delays { rise: time("tPLH(A,B-Y)"), fall: time("tPHL(A,B-Y)") },
            strobe: Delays { rise: time("tPLH(G-Y)"), fall: time("tPHL(G-Y)") },
            select: Delays { rise: time("tPLH(A/B-Y)"), fall: time("tPHL(A/B-Y)") },
        }
    }
}

/// What contention findings name the outputs by.
const Y: [&str; 4] = ["1Y", "2Y", "3Y", "4Y"];

/// What a selector drives Y to, from G, A/B, A and B.
fn select(g: Option<bool>, select: Option<bool>, a: Option<bool>, b: Option<bool>) -> Drive {
    let shown = match (g, select) {
        (Some(true), _) => Some(false),
        (Some(false), Some(false)) => a,
        (Some(false), Some(true)) => b,
        _ => None,
    };
    match shown {
        Some(true) => Drive::High,
        Some(false) => Drive::Low,
        None => Drive::Unknown,
    }
}

/// Put a 74LS157 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = LS_STANDARD.of(sim);
    let g = In::new(sim, pins.g);
    let s = In::new(sim, pins.select);
    for (pins, name) in pins.selectors.into_iter().zip(Y) {
        let [a, b] = [pins.a, pins.b].map(|net| In::new(sim, net));
        let output = Out::delayed(sim, pins.y, Time::ZERO, &through).push_pull(sim, name);
        sim.powered_spawn(move |cx| {
            let mut output = output.clone();
            async move {
                // A return of the power counts as a change of every input.
                let powered_at = cx.now();
                loop {
                    let drive = select(g.bit(), s.bit(), a.bit(), b.bit());
                    let inputs = [
                        (g, timing.strobe),
                        (s, timing.select),
                        (a, timing.data),
                        (b, timing.data),
                    ];
                    let delays = inputs
                        .into_iter()
                        .filter(|(input, _)| input.changed_at().max(powered_at) == cx.now())
                        .map(|(_, delays)| delays.to(drive));
                    output.drive_after(drive, delays.max().unwrap_or(Time::ZERO));
                    first([g, s, a, b].map(In::changed)).await;
                }
            }
        });
    }
}

/// The SN74LS157's delays, typical and at most, at VCC = 5 V and 25 °C.
pub const TABLE: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_5V;
    Table {
        rows: &[
            Row::delay("tPLH(A,B-Y)", TYPICAL.data.rise, MAX.data.rise),
            Row::delay("tPHL(A,B-Y)", TYPICAL.data.fall, MAX.data.fall),
            Row::delay("tPLH(G-Y)", TYPICAL.strobe.rise, MAX.strobe.rise),
            Row::delay("tPHL(G-Y)", TYPICAL.strobe.fall, MAX.strobe.fall),
            Row::delay("tPLH(A/B-Y)", TYPICAL.select.rise, MAX.select.rise),
            Row::delay("tPHL(A/B-Y)", TYPICAL.select.fall, MAX.select.fall),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    add(sim, pinout(pin), Timing::of(parameters, sim));
    None
};

/// TI's SN74LS157, from pages 1 and 5 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS157: Description = Description {
    names: &[("SN74LS157D", "D16"), ("SN74LS157N", "N16"), ("SN74LS157NS", "NS16")],
    pins: &[
        "A/B", "1A", "1B", "1Y", "2A", "2B", "2Y", "GND", "3Y", "3B", "3A", "4Y", "4B", "4A", "G",
        "VCC",
    ],
    supply: Some(LS),
    outputs: &[&LS_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SDLS058",
        "1988-03",
        "SN54157, SN54LS157, SN54LS158, SN54S157, SN54S158, SN74157, SN74LS157, SN74LS158, SN74S157, SN74S158 quadruple 2-line to 1-line data selectors/multiplexers, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls157.pdf",
    )],
    symbols: &[
        ("tPLH(A,B-Y)", "Delay from A or B to Y rising"),
        ("tPHL(A,B-Y)", "Delay from A or B to Y falling"),
        ("tPLH(G-Y)", "Delay from G to Y rising"),
        ("tPHL(G-Y)", "Delay from G to Y falling"),
        ("tPLH(A/B-Y)", "Delay from A/B to Y rising"),
        ("tPHL(A/B-Y)", "Delay from A/B to Y falling"),
    ],
    columns: &[Column { from: Voltage::from_mv(4750), parameters: TABLE, add: ADD }],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74LS157`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        select: pin("A/B"),
        g: pin("G"),
        selectors: [("1A", "1B", "1Y"), ("2A", "2B", "2Y"), ("3A", "3B", "3Y"), ("4A", "4B", "4Y")]
            .map(|(a, b, y)| Selector { a: pin(a), b: pin(b), y: pin(y) }),
    }
}

#[cfg(test)]
mod tests;
