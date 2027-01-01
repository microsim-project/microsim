//! The 74LS245: an octal bus transceiver with 3-state outputs.
//!
//! Written from Texas Instruments' SN54LS245/SN74LS245 datasheet, SDLS146B.
//! Other makers' parts behave the same, with their own timing.
//!
//! While OE is low, DIR high passes the A bus to the B bus, and DIR low
//! passes the B bus to the A bus. While OE is high, the buses are isolated:
//! both sides are in the high-impedance state (section 9.4 and table 1).
//!
//! The outputs drive both levels: while a side drives its bus, another
//! driver that drives the bus too is a
//! [`Contention`](microsim_core::FindingKind::Contention) finding. While OE
//! or DIR is not a plain 0 or 1, a side that may be driving is driven to a
//! level nobody knows, unless the other input rules it out. That includes
//! an open input: section 12.1 says that "inputs must not be left
//! floating". The hysteresis on the bus inputs (section 9.3.3) is not
//! modelled, as levels are digital.
//!
//! The datasheet gives no timing for DIR. A change of DIR while OE is low
//! turns one side off and the other on, and the model takes the disable
//! and enable times from OE for them.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{Delays, In, Out};
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::supply::LS;
use crate::buffer::{self, Disable, buffer};
use crate::description::{Add, Column, Description};
use crate::output::{Loaded, Output, Voltages};

/// The outputs, from the datasheet's electrical characteristics. It gives no
/// typical VOL.
const OUTPUT: Output = Output::new(&[Voltages::low(4_750, Loaded::limit(500, 24_000))]);

/// The nets the chip's pins are on, by the names of the datasheet's
/// section 6.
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
/// 7.6, at VCC = 5 V and 25 °C, the only conditions it gives them for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, from A or B to B or A.
    pub propagation: Delays,
    /// tPZH and tPZL, from OE to A or B high or low.
    pub enable: Delays,
    /// tPHZ, from OE to A or B leaving high.
    pub disable_from_high: Time,
    /// tPLZ, from OE to A or B leaving low.
    pub disable_from_low: Time,
}

impl Timing {
    /// Typical.
    pub const TYPICAL_5V: Timing = Timing {
        propagation: Delays::ns(8, 8),
        enable: Delays::ns(25, 27),
        disable_from_high: Time::from_ns(15),
        disable_from_low: Time::from_ns(15),
    };

    /// The maximum.
    pub const MAX_5V: Timing = Timing {
        propagation: Delays::ns(12, 12),
        enable: Delays::ns(40, 40),
        disable_from_high: Time::from_ns(28),
        disable_from_low: Time::from_ns(25),
    };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing {
            propagation: Delays { rise: time("tPLH"), fall: time("tPHL") },
            enable: Delays { rise: time("tPZH"), fall: time("tPZL") },
            disable_from_high: time("tPHZ"),
            disable_from_low: time("tPLZ"),
        }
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

/// Put a 74LS245 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = OUTPUT.of(sim);
    let delays = buffer::Timing {
        propagation: timing.propagation,
        enable: timing.enable,
        disable: Disable { from_high: timing.disable_from_high, from_low: timing.disable_from_low },
    };
    let controls = [In::new(sim, pins.oe), In::new(sim, pins.dir)];
    for channel in 0..8 {
        let (a, b) = (pins.a[channel], pins.b[channel]);
        let to_b = Out::delayed(sim, b, Time::ZERO, &through).push_pull(sim, B[channel]);
        buffer(sim, In::new(sim, a), controls, |levels| enabled(levels, true), to_b, delays);
        let to_a = Out::delayed(sim, a, Time::ZERO, &through).push_pull(sim, A[channel]);
        buffer(sim, In::new(sim, b), controls, |levels| enabled(levels, false), to_a, delays);
    }
}

/// The SN74LS245's delays, typical and at most, at VCC = 5 V and 25 °C.
pub const TABLE: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_5V;
    Table {
        rows: &[
            Row::delay("tPLH", TYPICAL.propagation.rise, MAX.propagation.rise),
            Row::delay("tPHL", TYPICAL.propagation.fall, MAX.propagation.fall),
            Row::delay("tPZH", TYPICAL.enable.rise, MAX.enable.rise),
            Row::delay("tPZL", TYPICAL.enable.fall, MAX.enable.fall),
            Row::delay("tPHZ", TYPICAL.disable_from_high, MAX.disable_from_high),
            Row::delay("tPLZ", TYPICAL.disable_from_low, MAX.disable_from_low),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    add(sim, pinout(pin), Timing::of(parameters, sim));
    None
};

/// TI's SN74LS245, from sections 6, 7.3 and 7.6 of its datasheet.
///
/// The datasheet gives one timing, which is taken for every supply.
pub static SN74LS245: Description = Description {
    names: &[
        ("SN74LS245DB", "DB20"),
        ("SN74LS245DW", "DW20"),
        ("SN74LS245N", "N20"),
        ("SN74LS245NS", "NS20"),
    ],
    pins: &[
        "DIR", "A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8", "GND", "B8", "B7", "B6", "B5", "B4",
        "B3", "B2", "B1", "OE", "VCC",
    ],
    supply: Some(LS),
    outputs: &[&OUTPUT],
    contents: None,
    documents: &[Document::new(
        "SDLS146",
        "B",
        "SN54LS245, SN74LS245 octal bus transceivers with 3-state outputs, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74ls245.pdf",
    )],
    symbols: &[
        ("tPLH", "Delay from A or B to the other side rising"),
        ("tPHL", "Delay from A or B to the other side falling"),
        ("tPZH", "Delay from OE to A or B driven high"),
        ("tPZL", "Delay from OE to A or B driven low"),
        ("tPHZ", "Delay from OE to A or B released from high"),
        ("tPLZ", "Delay from OE to A or B released from low"),
    ],
    columns: &[Column { from: Voltage::from_mv(4750), parameters: TABLE, add: ADD }],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74LS245`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins { dir: pin("DIR"), oe: pin("OE"), a: A.map(pin), b: B.map(pin) }
}

#[cfg(test)]
mod tests;
