//! The 74HC154: a 4-to-16 line decoder with two enable inputs.
//!
//! Written from Texas Instruments' CD74HC154 datasheet, SCHS152 rev D.
//! Other makers' parts behave the same, with their own timing.
//!
//! While E1 and E2 are both low, the output that A3 to A0 name is low, and
//! the others are high. While either enable is high, every output is
//! high, whatever the address does (the truth table).
//!
//! As with a [`gate`](crate::gate::gate), an output is driven to a level nobody
//! knows while an input it depends on is not a plain 0 or 1: an address or
//! enable input, unless the other enable is high.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::outputs::CD74_STANDARD;
use super::supply::HC;
use crate::decoder::{Enable, Input, decoder};
use crate::description::{Add, Column, Description};

/// The nets the chip's pins are on, by the names of the datasheet's
/// pinout.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0 to A3, A0 the least significant.
    pub address: [NetId; 4],
    /// E1, active low.
    pub e1: NetId,
    /// E2, active low.
    pub e2: NetId,
    /// Y0 to Y15, active low.
    pub y: [NetId; 16],
}

/// Propagation delays, from the datasheet's switching specifications.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tPLH and tPHL, from the address to an output.
    pub address_to_y: Time,
    /// tPLH and tPHL, from E1 or E2 to an output.
    pub enable_to_y: Time,
}

impl Timing {
    /// Typical, at VCC = 5 V, 25 °C and a load of 15 pF, the only typical
    /// figures the datasheet gives.
    pub const TYPICAL_5V: Timing =
        Timing { address_to_y: Time::from_ns(14), enable_to_y: Time::from_ns(14) };

    /// The maximum at VCC = 4.5 V, 25 °C and a 50 pF load.
    pub const MAX_25C_4V5: Timing =
        Timing { address_to_y: Time::from_ns(35), enable_to_y: Time::from_ns(35) };

    /// The maximum over −40 °C to 85 °C, at VCC = 4.5 V and a 50 pF load.
    pub const MAX_85C_4V5: Timing =
        Timing { address_to_y: Time::from_ns(44), enable_to_y: Time::from_ns(44) };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing { address_to_y: time("tPLH,tPHL(A-Y)"), enable_to_y: time("tPLH,tPHL(E1,E2-Y)") }
    }
}

/// What contention findings name the outputs by.
const Y: [&str; 16] = [
    "Y0", "Y1", "Y2", "Y3", "Y4", "Y5", "Y6", "Y7", "Y8", "Y9", "Y10", "Y11", "Y12", "Y13", "Y14",
    "Y15",
];

/// Put a 74HC154 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = CD74_STANDARD.of(sim);
    let address = pins.address.map(|net| In::new(sim, net));
    let enables = [pins.e1, pins.e2].map(|net| Enable { input: In::new(sim, net), active: false });
    let mut names = Y.into_iter();
    let outputs = pins.y.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, timing.address_to_y, &through).push_pull(sim, name)
    });
    decoder(sim, address, enables, outputs, move |input, _, _| match input {
        Input::Select(_) => timing.address_to_y,
        Input::Enable(_) => timing.enable_to_y,
    });
}

/// The CD74HC154's delays at VCC = 2 V, at most over −40 °C to 85 °C. The
/// datasheet gives no typical ones there.
pub const CD74_2V: Table = Table {
    rows: &[
        Row::at_most("tPLH,tPHL(A-Y)", Time::from_ns(220)),
        Row::at_most("tPLH,tPHL(E1,E2-Y)", Time::from_ns(220)),
    ],
};

/// The CD74HC154's delays: typical at VCC = 5 V, 25 °C and 15 pF, and at most
/// at VCC = 4.5 V and 50 pF over −40 °C to 85 °C.
pub const CD74_4V5: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_5V;
    const MAX: Timing = Timing::MAX_85C_4V5;
    Table {
        rows: &[
            Row::delay("tPLH,tPHL(A-Y)", TYPICAL.address_to_y, MAX.address_to_y),
            Row::delay("tPLH,tPHL(E1,E2-Y)", TYPICAL.enable_to_y, MAX.enable_to_y),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    add(sim, pinout(pin), Timing::of(parameters, sim));
    None
};

/// TI's CD74HC154, from pages 1 and 3 to 5 of its datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static CD74HC154: Description = Description {
    names: &[("CD74HC154E", "N24"), ("CD74HC154M", "DW24")],
    pins: &[
        "Y0", "Y1", "Y2", "Y3", "Y4", "Y5", "Y6", "Y7", "Y8", "Y9", "Y10", "GND", "Y11", "Y12",
        "Y13", "Y14", "Y15", "E1", "E2", "A3", "A2", "A1", "A0", "VCC",
    ],
    supply: Some(HC),
    outputs: &[&CD74_STANDARD],
    contents: None,
    documents: &[Document::new(
        "SCHS152",
        "D",
        "CD54HC154, CD74HC154, CD54HCT154, CD74HCT154 4- to 16-line decoder/demultiplexer, datasheet",
        "https://www.ti.com/lit/ds/symlink/cd74hc154.pdf",
    )],
    symbols: &[
        ("tPLH,tPHL(A-Y)", "Delay from the address to an output"),
        ("tPLH,tPHL(E1,E2-Y)", "Delay from E1 or E2 to an output"),
    ],
    columns: &[
        Column { from: Voltage::from_volts(2), parameters: CD74_2V, add: ADD },
        Column { from: Voltage::from_mv(4500), parameters: CD74_4V5, add: ADD },
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`CD74HC154`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins { address: ["A0", "A1", "A2", "A3"].map(pin), e1: pin("E1"), e2: pin("E2"), y: Y.map(pin) }
}

#[cfg(test)]
mod tests;
