//! The description of the W29N01HV.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::{Document, Handle};
use microsim_core::sim::Time;
use microsim_core::sim::net::NetId;
use microsim_core::units::Voltage;

use super::{Cycles, IO, OUTPUT, Pins, SIZE, Timing, add};
use crate::description::{Column, Contents, Description, Supply, UNCONNECTED};

const NC: &str = UNCONNECTED;

/// The pins of the TSOP, figure 3-1. Those that are not to be used are not
/// connected.
const PINS: &[&str] = &[
    NC, NC, NC, NC, NC, NC, "RY/#BY", "#RE", "#CE", NC, NC, "VCC", //
    "VSS", NC, NC, "CLE", "ALE", "#WE", "#WP", NC, NC, NC, NC, NC, //
    NC, NC, NC, NC, "IO0", "IO1", "IO2", "IO3", NC, NC, NC, "VSS", //
    "VCC", NC, NC, NC, "IO4", "IO5", "IO6", "IO7", NC, NC, NC, NC,
];

/// The delays of tables 10.6 and 10.7.
const ROWS: &[Row] = &[
    Row::at_most("tREA", Timing::MAX.re_to_output),
    Row::at_most("tCEA", Timing::MAX.ce_to_output),
    Row::at_most("tRHZ", Timing::MAX.re_disable),
    Row::at_most("tCHZ", Timing::MAX.ce_disable),
    Row::at_most("tWB", Timing::MAX.write_to_busy),
    Row::at_most("tR", Cycles::MAX.read),
    Row::delay("tPROG", Time::from_us(250), Cycles::MAX.program),
    Row::delay("tBERS", Time::from_ms(2), Cycles::MAX.erase),
];

/// The documents of the part.
const DOCUMENTS: &[Document] = &[Document::new(
    "W29N01HV",
    "C",
    "W29N01HV 1 Gbit 3.3V SLC NAND flash memory, datasheet",
    "https://docs.rs-online.com/b32b/0900766b81704014.pdf",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("tREA", "Delay from #RE falling to the data"),
    ("tCEA", "Delay from #CE falling to the data"),
    ("tRHZ", "Delay from #RE rising to the outputs released"),
    ("tCHZ", "Delay from #CE rising to the outputs released"),
    ("tWB", "Delay from #WE rising to RY/#BY low"),
    ("tR", "Time to read a page of the array"),
    ("tPROG", "Time to program a page"),
    ("tBERS", "Time to erase a block"),
];

/// The nets of the chip's pins, from the net on each pin of [`PINS`] by name.
pub(super) fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins {
        io: IO.map(pin),
        cle: pin("CLE"),
        ale: pin("ALE"),
        ce: pin("#CE"),
        we: pin("#WE"),
        re: pin("#RE"),
        wp: pin("#WP"),
        ready: pin("RY/#BY"),
    }
}

/// Winbond's W29N01HV in the TSOP with 48 pins.
pub static W29N01HV: Description = Description {
    names: &[("W29N01HVSINA", "TSOP48")],
    pins: PINS,
    supply: Some(Supply { vcc: "VCC", gnd: "VSS", ..Supply::vcc_to_gnd_between(2_700, 3_600) }),
    outputs: &[&OUTPUT],
    contents: Some(Contents { bytes: SIZE, new: Some(0xFF) }),
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[Column {
        from: Voltage::from_mv(2_700),
        parameters: Table { rows: ROWS },
        add: |sim, pin, parameters: &Parameters, contents| {
            let timing = Timing::MAX.with(parameters, sim);
            Some(Handle::new(add(sim, pinout(pin), timing, contents)))
        },
    }],
};
