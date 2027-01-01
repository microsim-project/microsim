//! The 74HCS138: a 3-to-8 line decoder with Schmitt-trigger inputs.
//!
//! Written from Texas Instruments' SN74HCS138 datasheet, SCLS832 rev B. It
//! decodes as the [74HC138](super::hc138) does, whose pins it has under other
//! names, and is faster and stronger.
//!
//! While G2 is high and G1 and G0 are low, the output that A2, A1 and A0 name
//! is low, and the others are high. While any strobe is inactive, every output
//! is high, whatever the address inputs do (table 8-1).
//!
//! As with a [`gate`](crate::gate::gate), an output is driven to a level nobody
//! knows while an input it depends on is not a plain 0 or 1: an address or
//! strobe input, unless another strobe is inactive.
//!
//! The hysteresis of the inputs (section 6.5) is not modelled, as with the
//! other logic chips: an input reads the level of its net.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::pin::{In, Out};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::supply::HC;
use crate::decoder::{Enable, Input, decoder};
use crate::description::{Add, Column, Description};
use crate::output::{Loaded, Output, Voltages};

/// Y0 to Y7, at 6 mA in section 6.5 and with the maximum current of section
/// 6.1. The values for 6 V, the highest supply, are left out, as the delays
/// are.
const OUTPUT: Output = Output::new(&[Voltages::new(
    4_500,
    Loaded::volts(180, 300, 6_000),
    Loaded::volts(4_300, 4_000, 6_000),
)])
.at_most(35);

/// The nets the chip's pins are on, by the names of the datasheet's table 5-1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0, A1 and A2, A0 the least significant.
    pub address: [NetId; 3],
    /// G0, active low.
    pub g0: NetId,
    /// G1, active low.
    pub g1: NetId,
    /// G2, active high.
    pub g2: NetId,
    /// Y0 to Y7, active low.
    pub y: [NetId; 8],
}

/// Propagation delays, from the datasheet's section 6.6.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tpd, from A0, A1 or A2 to any Y.
    pub address_to_y: Time,
    /// tpd, from G0, G1 or G2 to any Y.
    pub strobe_to_y: Time,
}

impl Timing {
    /// Typical, at VCC = 4.5 V, 25 °C and a 50 pF load.
    pub const TYPICAL_4V5: Timing =
        Timing { address_to_y: Time::from_ns(8), strobe_to_y: Time::from_ns(8) };

    /// The maximum over −40 °C to 125 °C, at VCC = 4.5 V and a 50 pF load.
    pub const MAX_4V5: Timing =
        Timing { address_to_y: Time::from_ns(19), strobe_to_y: Time::from_ns(19) };

    /// The timing of one part, whose `parameters` are of a table of this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol: &str| parameters.time(symbol, sim);
        Timing { address_to_y: time("tpd(A-Y)"), strobe_to_y: time("tpd(G-Y)") }
    }
}

/// What contention findings name the outputs by.
const Y: [&str; 8] = ["Y0", "Y1", "Y2", "Y3", "Y4", "Y5", "Y6", "Y7"];

/// Put a 74HCS138 on the board.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing) {
    let through = OUTPUT.of(sim);
    let address = pins.address.map(|net| In::new(sim, net));
    let enable = |net, active| Enable { input: In::new(sim, net), active };
    let strobes = [enable(pins.g2, true), enable(pins.g1, false), enable(pins.g0, false)];
    let mut names = Y.into_iter();
    let outputs = pins.y.map(|net| {
        let name = names.next().expect("a name for each output");
        Out::delayed(sim, net, timing.address_to_y, &through).push_pull(sim, name)
    });
    decoder(sim, address, strobes, outputs, move |input, _, _| match input {
        Input::Select(_) => timing.address_to_y,
        Input::Enable(_) => timing.strobe_to_y,
    });
}

/// The delays at VCC = 2 V: typical at 25 °C, and at most over −40 °C to 125
/// °C.
pub const AT_2V: Table = Table {
    rows: &[
        Row::delay("tpd(A-Y)", Time::from_ns(21), Time::from_ns(53)),
        Row::delay("tpd(G-Y)", Time::from_ns(22), Time::from_ns(54)),
    ],
};

/// The delays at VCC = 4.5 V: typical at 25 °C, and at most over −40 °C to
/// 125 °C.
pub const AT_4V5: Table = {
    const TYPICAL: Timing = Timing::TYPICAL_4V5;
    const MAX: Timing = Timing::MAX_4V5;
    Table {
        rows: &[
            Row::delay("tpd(A-Y)", TYPICAL.address_to_y, MAX.address_to_y),
            Row::delay("tpd(G-Y)", TYPICAL.strobe_to_y, MAX.strobe_to_y),
        ],
    }
};

/// Adds the part with the timing that its parameters have.
const ADD: Add = |sim, pin, parameters, _| {
    add(sim, pinout(pin), Timing::of(parameters, sim));
    None
};

/// TI's SN74HCS138, from sections 3, 5, 6.3 and 6.6 of its datasheet.
///
/// Its column for 6 V, the highest supply, is left out: there the part is a
/// little faster than its model.
pub static SN74HCS138: Description = Description {
    names: &[
        ("SN74HCS138PW", "PW16"),
        ("SN74HCS138D", "D16"),
        ("SN74HCS138BQB", "BQB16"),
        ("SN74HCS138DYY", "DYY16"),
    ],
    pins: &[
        "A0", "A1", "A2", "G0", "G1", "G2", "Y7", "GND", "Y6", "Y5", "Y4", "Y3", "Y2", "Y1", "Y0",
        "VCC",
    ],
    supply: Some(HC),
    outputs: &[&OUTPUT],
    contents: None,
    documents: &[Document::new(
        "SCLS832",
        "B",
        "SN74HCS138 3- to 8-line decoder/demultiplexer with Schmitt-trigger inputs, datasheet",
        "https://www.ti.com/lit/ds/symlink/sn74hcs138.pdf",
    )],
    symbols: &[
        ("tpd(A-Y)", "Delay from A0, A1 or A2 to Y"),
        ("tpd(G-Y)", "Delay from G0, G1 or G2 to Y"),
    ],
    columns: &[
        Column { from: Voltage::from_volts(2), parameters: AT_2V, add: ADD },
        Column { from: Voltage::from_mv(4500), parameters: AT_4V5, add: ADD },
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`SN74HCS138`] by
/// name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        address: ["A0", "A1", "A2"].map(pin),
        g0: pin("G0"),
        g1: pin("G1"),
        g2: pin("G2"),
        y: Y.map(pin),
    }
}

#[cfg(test)]
mod tests;
