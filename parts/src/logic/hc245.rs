//! The 74HC245: an octal bus transceiver with 3-state outputs.
//!
//! Written from Texas Instruments' SNx4HC245 datasheet, SCLS131 rev F.
//! Other makers' parts behave the same, with their own timing.
//!
//! While OE is low, DIR high passes the A bus to the B bus, and DIR low
//! passes the B bus to the A bus. While OE is high, the buses are isolated:
//! both sides are in the high-impedance state (section 8.1 and table 8-1).
//!
//! The outputs are push-pull: while a side drives its bus, another driver
//! that drives the bus too is a
//! [`Contention`](microsim_core::FindingKind::Contention) finding, as
//! section 9.2.1 warns. While OE or DIR is not a plain 0 or 1, a side that
//! may be driving is driven to a level nobody knows, unless the other
//! input rules it out. Section 8.1 asks for a pull-up on OE, to keep both
//! sides off their buses during power up.
//!
//! The datasheet gives no timing for DIR. A change of DIR while OE is low
//! turns one side off and the other on, and the model takes the disable
//! and enable times from OE for them.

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

/// The nets the chip's pins are on, by the names of the datasheet's
/// section 5.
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
/// 6.6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, from A or B to B or A.
    pub propagation: Time,
    /// ten, from OE to A or B.
    pub enable: Time,
    /// tdis, from OE to A or B.
    pub disable: Time,
}

impl Timing {
    /// Typical, at VCC = 4.5 V, 25 °C and a 50 pF load.
    pub const TYPICAL_4V5: Timing = Timing {
        propagation: Time::from_ns(15),
        enable: Time::from_ns(23),
        disable: Time::from_ns(25),
    };

    /// The SN74HC245's maximum over its temperature range, at VCC = 4.5 V
    /// and a 50 pF load.
    pub const MAX_SN74_4V5: Timing = Timing {
        propagation: Time::from_ns(26),
        enable: Time::from_ns(58),
        disable: Time::from_ns(50),
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing { propagation: time("tpd"), enable: time("ten"), disable: time("tdis") }
    }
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

/// Put a 74HC245 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = HC_BUS.of(sim);
    let delays = buffer::Timing::same(timing.propagation, timing.enable, timing.disable);
    let controls = [In::new(sim, pins.oe), In::new(sim, pins.dir)];
    for channel in 0..8 {
        let (a, b) = (pins.a[channel], pins.b[channel]);
        let to_b = Out::delayed(sim, b, timing.propagation, &through).push_pull(sim, B[channel]);
        buffer(sim, In::new(sim, a), controls, |levels| enabled(levels, true), to_b, delays);
        let to_a = Out::delayed(sim, a, timing.propagation, &through).push_pull(sim, A[channel]);
        buffer(sim, In::new(sim, b), controls, |levels| enabled(levels, false), to_a, delays);
    }
}

/// The SN74HC245's delays at VCC = 2 V: typical at 25 °C, and at most over −40
/// °C to 85 °C.
pub const SN74_2V: Table = Table {
    rows: &[
        Row::delay("tpd", Time::from_ns(40), Time::from_ns(130)),
        Row::delay("ten", Time::from_ns(125), Time::from_ns(290)),
        Row::delay("tdis", Time::from_ns(74), Time::from_ns(250)),
    ],
};

/// The SN74HC245's delays at VCC = 4.5 V: typical at 25 °C, and at most over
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

/// TI's SN74HC245, from sections 5, 6.3 and 6.6 of its datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HC245: Description = Description {
    names: &[
        ("SN74HC245DB", "DB20"),
        ("SN74HC245DW", "DW20"),
        ("SN74HC245N", "N20"),
        ("SN74HC245NS", "NS20"),
        ("SN74HC245PW", "PW20"),
    ],
    pins: &[
        "DIR", "A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8", "GND", "B8", "B7", "B6", "B5", "B4",
        "B3", "B2", "B1", "OE", "VCC",
    ],
    supply: Some(HC),
    outputs: &[&HC_BUS],
    contents: None,
    documents: &[Document::new(
        "SCLS131",
        "F",
        "SNx4HC245 octal bus transceivers with 3-state outputs, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hc245.pdf",
    )],
    symbols: &[
        ("tpd", "Delay from A or B to the other side"),
        ("ten", "Delay from OE to A or B driven"),
        ("tdis", "Delay from OE to A or B released"),
    ],
    columns: &[
        Column { from: Voltage::from_volts(2), parameters: SN74_2V, add: ADD },
        Column { from: Voltage::from_mv(4500), parameters: SN74_4V5, add: ADD },
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74HC245`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins { dir: pin("DIR"), oe: pin("OE"), a: A.map(pin), b: B.map(pin) }
}

#[cfg(test)]
mod tests;
