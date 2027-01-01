//! The descriptions of the W25Q16JV, by its ordering options.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::{Cycles, OUTPUT, Part, Pins, SIZE, Timing, add_with_unique_id};
use crate::description::{Column, Contents, Description, Supply};

/// The pins of the packages with eight pins or pads, from section 3.3. IO0 to
/// IO3 are DI, DO, WP and HOLD.
const PINS: &[&str] = &["CS", "DO", "WP", "GND", "DI", "CLK", "HOLD", "VCC"];

/// The supply of the operating ranges on page 57.
const SUPPLY: Supply = Supply::vcc_to_gnd_between(2_700, 3_600);

/// The datasheet does not say what a new chip holds.
const CONTENTS: Option<Contents> = Some(Contents { bytes: SIZE, new: None });

/// The times of pages 61 and 62, which are the same at every supply.
pub(super) const PARAMETERS: Table = Table {
    rows: &[
        Row::at_most("tCLQV", Timing::MAX_3V0.clock_to_output),
        Row::at_most("tSHQZ", Timing::MAX_3V0.disable),
        Row::delay("tW", Time::from_ms(10), Cycles::MAX.status),
        Row::delay("tPP", Time::from_us(400), Cycles::MAX.program),
        Row::delay("tSE", Time::from_ms(45), Cycles::MAX.sector),
        Row::delay("tBE1", Time::from_ms(120), Cycles::MAX.half_block),
        Row::delay("tBE2", Time::from_ms(150), Cycles::MAX.block),
        Row::delay("tCE", Time::from_ms(5_000), Cycles::MAX.chip),
        // "Read Unique ID Number (4Bh)", page 46: "a factory-set read-only
        // 64-bit number that is unique to each W25Q16JV device".
        Row::identifier("UID", 8),
    ],
};

/// The nets of the chip's pins, from the net on each pin of [`PINS`] by name.
pub(super) fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        cs: pin("CS"),
        clk: pin("CLK"),
        di: pin("DI"),
        r#do: pin("DO"),
        wp: pin("WP"),
        hold: pin("HOLD"),
    }
}

/// Add a `part` with the requirements of `timing`, and the times and the unique
/// ID that `parameters` has.
fn place(
    sim: &mut Builder,
    pin: &dyn Fn(&str) -> NetId,
    parameters: &Parameters,
    contents: &[u8],
    part: Part,
    timing: Timing,
) -> Option<Handle> {
    let timing = timing.with(parameters, sim);
    let id = parameters.identifier("UID", sim);
    Some(Handle::new(add_with_unique_id(sim, pinout(pin), part, timing, contents, id)))
}

/// The documents of the parts.
const DOCUMENTS: &[Document] = &[Document::new(
    "W25Q16JV",
    "H",
    "W25Q16JV 3V 16M-bit serial flash memory with dual/quad SPI",
    "https://www.winbond.com/resource-files/w25q16jv%20spi%20revh%2004082019%20plus.pdf",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("tCLQV", "Delay from CLK low to the outputs valid"),
    ("tSHQZ", "Delay from CS high to the outputs released"),
    ("tW", "Time to write the status registers"),
    ("tPP", "Time to program a page or a security register"),
    ("tSE", "Time to erase a sector or a security register"),
    ("tBE1", "Time to erase a block of 32 Kbyte"),
    ("tBE2", "Time to erase a block of 64 Kbyte"),
    ("tCE", "Time to erase the whole memory"),
    ("UID", "Unique ID"),
];

/// Winbond's W25Q16JV-IQ and -JQ, whose Quad Enable is fixed at 1.
///
/// Its names are the product numbers of page 72, without the WLCSP.
pub static W25Q16JV_Q: Description = Description {
    names: &[
        ("W25Q16JVSNIQ", "SN"),
        ("W25Q16JVSSIQ", "SS"),
        ("W25Q16JVUXIQ", "UX"),
        ("W25Q16JVUUIQ", "UU"),
        ("W25Q16JVXGIQ", "XG"),
        ("W25Q16JVZPIQ", "ZP"),
        ("W25Q16JVSNJQ", "SN"),
        ("W25Q16JVSSJQ", "SS"),
        ("W25Q16JVUXJQ", "UX"),
        ("W25Q16JVUUJQ", "UU"),
        ("W25Q16JVXGJQ", "XG"),
        ("W25Q16JVZPJQ", "ZP"),
    ],
    pins: PINS,
    supply: Some(SUPPLY),
    outputs: &[&OUTPUT],
    contents: CONTENTS,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[
        Column {
            from: Voltage::from_mv(2_700),
            parameters: PARAMETERS,
            add: |sim, pin, parameters, contents| {
                place(sim, pin, parameters, contents, Part::Iq, Timing::MAX_2V7)
            },
        },
        Column {
            from: Voltage::from_mv(3_000),
            parameters: PARAMETERS,
            add: |sim, pin, parameters, contents| {
                place(sim, pin, parameters, contents, Part::Iq, Timing::MAX_3V0)
            },
        },
    ],
};

/// Winbond's W25Q16JV-IM and -JM, whose Quad Enable is 0 from the factory.
///
/// Its names are the product numbers of page 73.
pub static W25Q16JV_M: Description = Description {
    names: &[
        ("W25Q16JVSNIM", "SN"),
        ("W25Q16JVSSIM", "SS"),
        ("W25Q16JVUXIM", "UX"),
        ("W25Q16JVUUIM", "UU"),
        ("W25Q16JVZPIM", "ZP"),
        ("W25Q16JVSNJM", "SN"),
        ("W25Q16JVSSJM", "SS"),
        ("W25Q16JVUXJM", "UX"),
        ("W25Q16JVUUJM", "UU"),
        ("W25Q16JVZPJM", "ZP"),
    ],
    pins: PINS,
    supply: Some(SUPPLY),
    outputs: &[&OUTPUT],
    contents: CONTENTS,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[
        Column {
            from: Voltage::from_mv(2_700),
            parameters: PARAMETERS,
            add: |sim, pin, parameters, contents| {
                place(sim, pin, parameters, contents, Part::Im, Timing::MAX_2V7)
            },
        },
        Column {
            from: Voltage::from_mv(3_000),
            parameters: PARAMETERS,
            add: |sim, pin, parameters, contents| {
                place(sim, pin, parameters, contents, Part::Im, Timing::MAX_3V0)
            },
        },
    ],
};
