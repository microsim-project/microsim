//! The descriptions of the APS6408L-3OBMx, by its temperature range.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::{OUTPUT, Pins, Timing, add};
use crate::description::{Column, Description, Second, Supply, UNCONNECTED};

/// The balls of the package BA, section 2, row by row: A2 to A5, B1 to B5, and
/// so on to E5. RESET# is RST# there. VSSQ is on VSS. The ball C2 is reserved
/// for a second CE#.
const PINS: &[&str] = &[
    UNCONNECTED,
    "CE",
    "RST",
    UNCONNECTED,
    UNCONNECTED,
    "CLK",
    "VSS",
    "VDD",
    UNCONNECTED,
    "VSS",
    UNCONNECTED,
    "DQS",
    "ADQ2",
    UNCONNECTED,
    "VDDQ",
    "ADQ1",
    "ADQ0",
    "ADQ3",
    "ADQ4",
    "ADQ7",
    "ADQ6",
    "ADQ5",
    "VDDQ",
    "VSS",
];

/// The supplies of table 25.
const SUPPLY: Supply = Supply {
    vcc: "VDD",
    gnd: "VSS",
    io: Some(Second { name: "VDDQ", range: Supply::vcc_to_gnd_between(2_700, 3_600).range }),
    ..Supply::vcc_to_gnd_between(2_700, 3_600)
};

/// The delays of tables 28 and 29.
const PARAMETERS: Table = Table {
    rows: &[
        Row::between("tDQSCK", Time::from_ns(2), Timing::STANDARD.clock_to_strobe),
        Row::at_most("tDQSQ", Timing::STANDARD.strobe_to_data),
        Row::between("tCQLZ", Time::from_ns(1), Timing::STANDARD.clock_to_strobe_low),
        Row::at_most("tHZ", Timing::STANDARD.disable),
        Row::between("tRBXwait", Time::from_ns(10), Timing::STANDARD.row_crossing),
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`PINS`] by name.
pub(super) fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    let adq = ["ADQ0", "ADQ1", "ADQ2", "ADQ3", "ADQ4", "ADQ5", "ADQ6", "ADQ7"].map(pin);
    Pins { ce: pin("CE"), clk: pin("CLK"), adq, dqs: pin("DQS"), reset: pin("RST") }
}

fn place(
    sim: &mut Builder,
    pin: &dyn Fn(&str) -> NetId,
    parameters: &Parameters,
    timing: Timing,
) -> Option<Handle> {
    let timing = timing.with(parameters, sim);
    Some(Handle::new(add(sim, pinout(pin), timing)))
}

/// The documents of the parts.
const DOCUMENTS: &[Document] = &[Document::new(
    "APS6408L-3OBMx",
    "4.0",
    "APS6408L-3OBMx 64 Mbit double-data-rate OPI Xccela PSRAM, datasheet",
    "https://www.apmemory.com/tw/downloadFiles/0324112221b2583847",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("tDQSCK", "Delay from CLK to DQS/DM"),
    ("tDQSQ", "Delay from DQS/DM to the data"),
    ("tCQLZ", "Delay from CLK rising to DQS/DM low"),
    ("tHZ", "Delay from CE rising to the outputs released"),
    ("tRBXwait", "Time that a read waits between two rows"),
];

/// AP Memory's APS6408L-3OBM in a package, for -40 °C to 85 °C.
pub static APS6408L_3OBM: Description = Description {
    names: &[("APS6408L-3OBM-BA", "BA")],
    pins: PINS,
    supply: Some(SUPPLY),
    outputs: &[&OUTPUT],
    contents: None,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[Column {
        from: Voltage::from_mv(2_700),
        parameters: PARAMETERS,
        add: |sim, pin, parameters, _| place(sim, pin, parameters, Timing::STANDARD),
    }],
};

/// AP Memory's APS6408L-3OBMX in a package, for -40 °C to 105 °C.
pub static APS6408L_3OBMX: Description = Description {
    names: &[("APS6408L-3OBMX-BA", "BA")],
    pins: PINS,
    supply: Some(SUPPLY),
    outputs: &[&OUTPUT],
    contents: None,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[Column {
        from: Voltage::from_mv(2_700),
        parameters: PARAMETERS,
        add: |sim, pin, parameters, _| place(sim, pin, parameters, Timing::EXTENDED),
    }],
};
