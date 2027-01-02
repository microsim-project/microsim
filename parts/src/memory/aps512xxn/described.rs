//! The descriptions of the APS512XXN-OBRx, by its temperature range and
//! package.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::{EXTENDED, OUTPUT, Pins, STANDARD, Timing, add};
use crate::description::{Column, Description, Supply, UNCONNECTED};

/// The balls of the package BG, section 2.1, row by row: A2 to A5, B1 to B5,
/// and so on to E5.
const BALLS_24: &[&str] = &[
    "DQ10", "CE", "DQ11", "DQ12", "DQ9", "CLK", "DQS1", "DQ13", "DQ14", "VSS", "DQ8", "DQS0",
    "ADQ2", "DQ15", "VDD", "ADQ1", "ADQ0", "ADQ3", "ADQ4", "ADQ7", "ADQ6", "ADQ5", "VDD", "VSS",
];

/// The balls of the package BE, section 2.2, row by row from A1 to G7.
#[rustfmt::skip]
const BALLS_49: &[&str] = &[
    "VDD", "VSS", "VDD", "VSS", "VDD", "VSS", "VDD",
    UNCONNECTED, "ADQ2", "ADQ3", "VDD", "DQ15", "DQ13", "DQ12",
    "ADQ1", "ADQ5", "ADQ4", UNCONNECTED, "DQ9", "DQ14", "DQ11",
    "ADQ0", "VSS", "ADQ6", "ADQ7", "DQ8", "VSS", "DQ10",
    UNCONNECTED, UNCONNECTED, "VSS", "VSS", "VSS", "DQS1", UNCONNECTED,
    UNCONNECTED, UNCONNECTED, UNCONNECTED, UNCONNECTED, UNCONNECTED, "DQS0", UNCONNECTED,
    UNCONNECTED, "CLK", "VDD", "VSS", "VDD", "CE", UNCONNECTED,
];

/// The supply of table 26. VDDQ is on VDD inside the package (table 2).
const SUPPLY: Supply =
    Supply { vcc: "VDD", gnd: "VSS", ..Supply::vcc_to_gnd_between(1_620, 1_980) };

/// The delays of tables 29 and 30.
const PARAMETERS: Table = Table {
    rows: &[
        Row::between("tDQSCK", Time::from_ns(2), STANDARD.clock_to_strobe),
        Row::at_most("tDQSQ", STANDARD.strobe_to_data),
        Row::between("tCQLZ", Time::from_ns(1), STANDARD.clock_to_strobe_low),
        Row::at_most("tHZ", STANDARD.disable),
        Row::between("tRBXwait", Time::from_ns(30), STANDARD.row_crossing),
    ],
};

/// The nets of the chip's pins, from the net on each pin by name.
pub(super) fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    let adq = [
        "ADQ0", "ADQ1", "ADQ2", "ADQ3", "ADQ4", "ADQ5", "ADQ6", "ADQ7", "DQ8", "DQ9", "DQ10",
        "DQ11", "DQ12", "DQ13", "DQ14", "DQ15",
    ];
    Pins { ce: pin("CE"), clk: pin("CLK"), adq: adq.map(pin), dqs: ["DQS0", "DQS1"].map(pin) }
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

/// The documents of the parts. AP Memory's page has only the successor's, so
/// this is a shop's copy.
const DOCUMENTS: &[Document] = &[Document::new(
    "APS512XXN-OBRx",
    "1.3",
    "APS512XXN-OBRx 512 Mbit DDR octal SPI PSRAM (x8 and x16), datasheet",
    "https://cdn.shopify.com/s/files/1/0803/9211/files/APM_PSRAM_OPI_HPI_Xccela_512Mb_APS512XXN-OBRx_v1.3_PKG.pdf?v=1743274974",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("tDQSCK", "Delay from CLK to DQS/DM"),
    ("tDQSQ", "Delay from DQS/DM to the data"),
    ("tCQLZ", "Delay from CLK rising to DQS/DM low"),
    ("tHZ", "Delay from CE rising to the outputs released"),
    ("tRBXwait", "Time that a read waits between two rows"),
];

/// What the parts have in common, here that of the APS512XXN-OBR in the 24-ball
/// package.
const COMMON: Description = Description {
    names: &[("APS512XXN-OBR-BG", "BG")],
    pins: BALLS_24,
    supply: Some(SUPPLY),
    outputs: &[&OUTPUT],
    contents: None,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[Column {
        from: Voltage::from_mv(1_620),
        parameters: PARAMETERS,
        add: |sim, pin, parameters, _| place(sim, pin, parameters, STANDARD),
    }],
};

const EXTENDED_COLUMNS: &[Column] = &[Column {
    from: Voltage::from_mv(1_620),
    parameters: PARAMETERS,
    add: |sim, pin, parameters, _| place(sim, pin, parameters, EXTENDED),
}];

/// AP Memory's APS512XXN-OBR in a package with 24 balls, for -40 °C to 85 °C.
pub static APS512XXN_OBR_BG: Description = COMMON;

/// AP Memory's APS512XXN-OBR in a package with 49 balls, for -40 °C to 85 °C.
pub static APS512XXN_OBR_BE: Description =
    Description { names: &[("APS512XXN-OBR-BE", "BE")], pins: BALLS_49, ..COMMON };

/// AP Memory's APS512XXN-OBRX in a package with 24 balls, for -40 °C to 105 °C.
pub static APS512XXN_OBRX_BG: Description =
    Description { names: &[("APS512XXN-OBRX-BG", "BG")], columns: EXTENDED_COLUMNS, ..COMMON };

/// AP Memory's APS512XXN-OBRX in a package with 49 balls, for -40 °C to 105 °C.
pub static APS512XXN_OBRX_BE: Description = Description {
    names: &[("APS512XXN-OBRX-BE", "BE")],
    pins: BALLS_49,
    columns: EXTENDED_COLUMNS,
    ..COMMON
};
