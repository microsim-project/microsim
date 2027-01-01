//! The descriptions of the grades of the MT45W4MW16BCGB.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::sim::Time;
use microsim_core::sim::net::NetId;
use microsim_core::units::Voltage;

use super::{ADDRESS, DATA, OUTPUT, Pins, Timing, add};
use crate::description::{Column, Description, Second, Supply, UNCONNECTED};

/// The balls of the package, figure 1, row by row: A1 to A6, B1 to B6, and so
/// on to J6. VSSQ is on VSS.
const PINS: &[&str] = &[
    "LB#",
    "OE#",
    "A0",
    "A1",
    "A2",
    "CRE", //
    "DQ8",
    "UB#",
    "A3",
    "A4",
    "CE#",
    "DQ0", //
    "DQ9",
    "DQ10",
    "A5",
    "A6",
    "DQ1",
    "DQ2", //
    "VSS",
    "DQ11",
    "A17",
    "A7",
    "DQ3",
    "VCC", //
    "VCCQ",
    "DQ12",
    "A21",
    "A16",
    "DQ4",
    "VSS", //
    "DQ14",
    "DQ13",
    "A14",
    "A15",
    "DQ5",
    "DQ6", //
    "DQ15",
    "A19",
    "A12",
    "A13",
    "WE#",
    "DQ7", //
    "A18",
    "A8",
    "A9",
    "A10",
    "A11",
    "A20", //
    "WAIT",
    "CLK",
    "ADV#",
    UNCONNECTED,
    UNCONNECTED,
    UNCONNECTED,
];

/// The supplies of table 11.
const SUPPLY: Supply = Supply {
    vcc: "VCC",
    gnd: "VSS",
    io: Some(Second { name: "VCCQ", range: Supply::vcc_to_gnd_between(1_700, 3_300).range }),
    ..Supply::vcc_to_gnd_between(1_700, 1_950)
};

/// The delays of tables 16 and 17.
const fn rows(timing: &Timing) -> [Row; 11] {
    [
        Row::at_most("tAA", timing.address_to_output),
        Row::at_most("tAADV", timing.adv_to_output),
        Row::at_most("tAPA", timing.page_to_output),
        Row::at_most("tBA", timing.byte_to_output),
        Row::at_most("tCO", timing.ce_to_output),
        Row::at_most("tOE", timing.oe_to_output),
        Row::at_most("tBOE", timing.burst_oe_to_output),
        Row::at_most("tACLK", timing.clock_to_output),
        Row::at_least("tKOH", timing.clock_hold),
        Row::at_least("tOH", timing.output_hold),
        Row::between("tCEW", Time::from_ns(1), timing.ce_to_wait),
    ]
}

/// The documents of the part.
const DOCUMENTS: &[Document] = &[Document::new(
    "MT45W4MW16BCGB",
    "F",
    "MT45W4MW16BCGB 64 Mbit (4M x 16) async/page/burst CellularRAM 1.5 memory, datasheet",
    "https://media.digikey.com/pdf/Data%20Sheets/Micron%20Technology%20Inc%20PDFs/MT45W4MW16BCGB.pdf",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("tAA", "Delay from the address to the data"),
    ("tAADV", "Delay from ADV# falling to the data"),
    ("tAPA", "Delay from the address to the data within a page"),
    ("tBA", "Delay from LB# or UB# falling to the data"),
    ("tCO", "Delay from CE# falling to the data"),
    ("tOE", "Delay from OE# falling to the data"),
    ("tBOE", "Delay from OE# falling to the data in a burst"),
    ("tACLK", "Delay from CLK to the data of a burst"),
    ("tKOH", "Time that the data of a burst hold after CLK"),
    ("tOH", "Time that the data hold after a change of the address"),
    ("tCEW", "Delay from CE# falling to WAIT"),
];

/// The nets of the chip's pins, from the net on each pin of [`PINS`] by name.
pub(super) fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        address: ADDRESS.map(pin),
        data: DATA.map(pin),
        clk: pin("CLK"),
        adv: pin("ADV#"),
        cre: pin("CRE"),
        ce: pin("CE#"),
        oe: pin("OE#"),
        we: pin("WE#"),
        bytes: [pin("LB#"), pin("UB#")],
        wait: pin("WAIT"),
    }
}

macro_rules! grade {
    ($(#[$doc:meta])* $name:ident, $part:literal, $timing:ident) => {
        $(#[$doc])*
        pub static $name: Description = Description {
            names: &[($part, "VFBGA54")],
            pins: PINS,
            supply: Some(SUPPLY),
            outputs: &[&OUTPUT],
            contents: None,
            documents: DOCUMENTS,
            symbols: SYMBOLS,
            columns: &[Column {
                from: Voltage::from_mv(1_700),
                parameters: Table { rows: &rows(&Timing::$timing) },
                add: |sim, pin, parameters: &Parameters, _| {
                    let timing = Timing::$timing.with(parameters, sim);
                    Some(Handle::new(add(sim, pinout(pin), timing)))
                },
            }],
        };
    };
}

grade! {
    /// Micron's MT45W4MW16BCGB-7013 in a package, for 133 MHz.
    MT45W4MW16BCGB_7013, "MT45W4MW16BCGB-7013", MT45W4MW16BCGB_7013
}
grade! {
    /// Micron's MT45W4MW16BCGB-701 in a package, for 104 MHz.
    MT45W4MW16BCGB_701, "MT45W4MW16BCGB-701", MT45W4MW16BCGB_701
}
grade! {
    /// Micron's MT45W4MW16BCGB-708 in a package, for 80 MHz.
    MT45W4MW16BCGB_708, "MT45W4MW16BCGB-708", MT45W4MW16BCGB_708
}
