//! The descriptions of the MX25LM51245G, by its package.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::{Cycles, OUTPUT, Pins, SIZE, Timing, add};
use crate::description::{Column, Contents, Description, Second, Supply, UNCONNECTED};

/// The balls of the BGA, section 3, row by row: A2 to A5, B1 to B5, and so on
/// to E5. VSSQ is on GND. Those that are not to be used are not connected.
const BALLS: &[&str] = &[
    UNCONNECTED,
    UNCONNECTED,
    "RESET",
    "ECS",
    UNCONNECTED,
    "SCLK",
    "GND",
    "VCC",
    UNCONNECTED,
    "GND",
    "CS",
    "DQS",
    "SIO2",
    UNCONNECTED,
    "VCCQ",
    "SIO1",
    "SIO0",
    "SIO3",
    "SIO4",
    "SIO7",
    "SIO6",
    "SIO5",
    "VCCQ",
    "GND",
];

/// The pins of the SOP, section 3.
const PINS: &[&str] = &[
    "SIO3", "VCC", "RESET", "SIO7", "SIO5", "GND", "CS", "SIO1", "SIO2", "GND", "VCC", "SIO6",
    "DQS", "SIO4", "SIO0", "SCLK",
];

/// The supply of table 25.
const SUPPLY: Supply = Supply::vcc_to_gnd_between(2_700, 3_600);

/// Section 16-1: "each byte contains FFh".
const CONTENTS: Option<Contents> = Some(Contents { bytes: SIZE, new: Some(0xFF) });

/// The times of table 24, for a load of 30 pF.
const PARAMETERS: Table = Table {
    rows: &[
        Row::at_most("tCLQV", Timing::MAX.clock_to_output),
        Row::at_most("tDQSQ", Timing::MAX.strobe_to_data),
        Row::at_most("tSHQZ", Timing::MAX.disable),
        Row::at_most("tECSV", Timing::MAX.clock_to_error),
        Row::at_most("tW", Cycles::MAX.status),
        Row::at_most("tW2N", Cycles::MAX.defaults),
        Row::delay("tPP", Time::from_us(150), Cycles::MAX.program),
        Row::delay("tSE", Time::from_ms(25), Cycles::MAX.sector),
        Row::delay("tBE", Time::from_ms(220), Cycles::MAX.block),
        Row::delay("tCE", Time::from_ms(150_000), Cycles::MAX.chip),
    ],
};

/// The nets of the chip's pins, from the net on each pin by name.
fn pinout(pin: &dyn Fn(&str) -> NetId, has_ecs: bool) -> Pins {
    let sio = ["SIO0", "SIO1", "SIO2", "SIO3", "SIO4", "SIO5", "SIO6", "SIO7"].map(pin);
    Pins {
        cs: pin("CS"),
        sclk: pin("SCLK"),
        sio,
        dqs: pin("DQS"),
        reset: pin("RESET"),
        ecs: has_ecs.then(|| pin("ECS")),
    }
}

fn place(
    sim: &mut Builder,
    pins: Pins,
    parameters: &Parameters,
    contents: &[u8],
) -> Option<Handle> {
    let timing = Timing::MAX.with(parameters, sim);
    Some(Handle::new(add(sim, pins, timing, contents)))
}

/// The documents of the parts.
const DOCUMENTS: &[Document] = &[Document::new(
    "PM2357",
    "1.1",
    "MX25LM51245G 3 V 512 Mbit octaflash memory, datasheet",
    "https://www.macronix.com/Lists/Datasheet/Attachments/8729/MX25LM51245G,%203V,%20512Mb,%20v1.1.pdf",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("tCLQV", "Delay from SCLK to the data"),
    ("tDQSQ", "Delay from DQS to the data"),
    ("tSHQZ", "Delay from CS rising to the outputs released"),
    ("tECSV", "Delay from SCLK to ECS"),
    ("tW", "Time to write the status or the configuration register"),
    ("tW2N", "Time to write a non-volatile bit of Configuration Register 2"),
    ("tPP", "Time to program a page"),
    ("tSE", "Time to erase a sector"),
    ("tBE", "Time to erase a block"),
    ("tCE", "Time to erase the whole memory"),
];

/// Macronix's MX25LM51245G in the BGA with 24 balls.
pub static MX25LM51245G_XD: Description = Description {
    names: &[("MX25LM51245GXDI00", "XD")],
    pins: BALLS,
    supply: Some(Supply {
        io: Some(Second { name: "VCCQ", range: SUPPLY.range }),
        ..Supply::vcc_to_gnd_between(2_700, 3_600)
    }),
    outputs: &[&OUTPUT],
    contents: CONTENTS,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[Column {
        from: Voltage::from_mv(2_700),
        parameters: PARAMETERS,
        add: |sim, pin, parameters, contents| place(sim, pinout(pin, true), parameters, contents),
    }],
};

/// Macronix's MX25LM51245G in the SOP with 16 pins, which has no ECS#.
pub static MX25LM51245G_M: Description = Description {
    names: &[("MX25LM51245GMI00", "M")],
    pins: PINS,
    supply: Some(SUPPLY),
    outputs: &[&OUTPUT],
    contents: CONTENTS,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[Column {
        from: Voltage::from_mv(2_700),
        parameters: PARAMETERS,
        add: |sim, pin, parameters, contents| place(sim, pinout(pin, false), parameters, contents),
    }],
};
