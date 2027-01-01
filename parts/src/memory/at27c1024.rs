//! The AT27C1024: a 64K × 16 one-time programmable EPROM, read here only.
//!
//! Written from Atmel's AT27C1024 datasheet, 0019N, April 2011, by section.
//! Other makers' 27C1024 behave much the same, with their own timing.
//!
//! While CE and OE are low, the outputs show the word at A0 to A15. While
//! OE is high, they are at high impedance, and while CE is high too, the
//! chip on standby (table 5-1). PGM and VPP do not matter to a read, which
//! the table marks X for them.
//!
//! The datasheet gives only the longest times of a read (table 5-4, figure
//! 5-1), so the model is as slow as it allows, and shows what it does not
//! know as levels nobody knows:
//!
//! - When the address changes while the outputs show a word, they hold it for
//!   tOH and are then at levels nobody knows. They show the new word once tACC
//!   has passed since the address last changed, tCE since CE fell and tOE since
//!   OE fell.
//! - When CE or OE falls and turns the outputs on, they leave high impedance at
//!   once, at levels nobody knows until the word is valid, as figure 5-1 draws
//!   them.
//! - When CE or OE rises, the outputs hold the word for tOH, which is "from
//!   address, CE or OE, whichever occurred first", then are at levels nobody
//!   knows until tDF has passed, and float from then. On hardware they float
//!   somewhere in that time.
//! - While CE or OE floats or is at a level nobody knows, and the other does
//!   not turn the outputs off, they are driven to levels nobody knows. While an
//!   address input floats or is at a level nobody knows, so is the word that
//!   the outputs show.
//!
//! Programming needs 13 V on VPP, and the product identification 12 V on
//! A9 (table 5-1). The simulation has only logic levels, so neither can
//! happen, and the model does not look at VPP and PGM.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::eprom;
use crate::description::{Column, Contents, Description, Supply};

/// How many words the chip holds.
pub const WORDS: usize = 1 << 16;

/// The nets the chip's pins are on, by the names of the datasheet's
/// section 2.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0 to A15, A0 the least significant.
    pub address: [NetId; 16],
    /// O0 to O15, O0 the least significant.
    pub data: [NetId; 16],
    /// CE, chip enable, active low.
    pub ce: NetId,
    /// OE, output enable, active low.
    pub oe: NetId,
}

/// The times of a read, from the AC characteristics of table 5-4.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tACC, address to output delay, at most.
    pub address_to_output: Time,
    /// tCE, CE to output delay, at most.
    pub ce_to_output: Time,
    /// tOE, OE to output delay, at most.
    pub oe_to_output: Time,
    /// tDF, OE or CE high to output float, at most.
    pub output_float: Time,
    /// tOH, output hold from address, CE or OE, at least.
    pub output_hold: Time,
}

impl Timing {
    /// The AT27C1024-45.
    pub const AT27C1024_45: Timing = Timing {
        address_to_output: Time::from_ns(45),
        ce_to_output: Time::from_ns(45),
        oe_to_output: Time::from_ns(20),
        output_float: Time::from_ns(20),
        output_hold: Time::from_ns(7),
    };

    /// The AT27C1024-70.
    pub const AT27C1024_70: Timing = Timing {
        address_to_output: Time::from_ns(70),
        ce_to_output: Time::from_ns(70),
        oe_to_output: Time::from_ns(25),
        output_float: Time::from_ns(25),
        output_hold: Time::from_ns(7),
    };

    /// The times of one part, whose `parameters` are of a description in this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            address_to_output: time("tACC"),
            ce_to_output: time("tCE"),
            oe_to_output: time("tOE"),
            output_float: time("tDF"),
            output_hold: time("tOH"),
        }
    }
}

/// The names of the address pins.
const ADDRESS: [&str; 16] = [
    "A0", "A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8", "A9", "A10", "A11", "A12", "A13", "A14",
    "A15",
];

/// The names of the outputs.
const DATA: [&str; 16] = [
    "O0", "O1", "O2", "O3", "O4", "O5", "O6", "O7", "O8", "O9", "O10", "O11", "O12", "O13", "O14",
    "O15",
];

/// Put an AT27C1024 on the board, holding `words`.
///
/// # Panics
///
/// If `words` is not [`WORDS`] long.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing, words: Vec<u16>) {
    assert_eq!(words.len(), WORDS, "an AT27C1024 holds 65536 words");
    let pins = eprom::Pins { address: pins.address, data: pins.data, ce: pins.ce, oe: pins.oe };
    let timing = eprom::Timing {
        address_to_output: timing.address_to_output,
        ce_to_output: timing.ce_to_output,
        oe_to_output: timing.oe_to_output,
        output_float: timing.output_float,
        output_hold: timing.output_hold,
        hold_after_disable: true,
    };
    eprom::add(sim, pins, DATA, timing, words);
}

/// The pins of its DIP packages, from section 2.
const PINS: &[&str] = &[
    "VPP", "CE", "O15", "O14", "O13", "O12", "O11", "O10", "O9", "O8", "GND", "O7", "O6", "O5",
    "O4", "O3", "O2", "O1", "O0", "OE", "A0", "A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8",
    "GND", "A9", "A10", "A11", "A12", "A13", "A14", "A15", "NC", "PGM", "VCC",
];

/// The supply of table 5-2.
const SUPPLY: Supply = Supply::vcc_to_gnd(4_500, 5_000, 5_500);

/// What it holds. The datasheet does not say what a new one does.
const CONTENTS: Option<Contents> = Some(Contents { bytes: 2 * WORDS, new: None });

/// The column of a part with the parameters `rows`.
const fn column(rows: &'static [Row]) -> Column {
    Column {
        from: Voltage::from_mv(4500),
        parameters: Table { rows },
        add: |sim, pin, parameters, contents| {
            add(sim, pinout(pin), Timing::of(parameters, sim), eprom::words(contents));
            None
        },
    }
}

/// The documents of the parts.
const DOCUMENTS: &[Document] = &[Document::new(
    "0019",
    "N",
    "AT27C1024 1-Mbit (64K x 16) OTP EPROM, datasheet",
    "https://ww1.microchip.com/downloads/en/DeviceDoc/doc0019.pdf",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("tACC", "Delay from the address to the outputs valid"),
    ("tCE", "Delay from CE low to the outputs valid"),
    ("tOE", "Delay from OE low to the outputs valid"),
    ("tDF", "Delay from CE or OE high to the outputs released"),
    ("tOH", "Time that the outputs hold their levels after a change of the address, CE or OE"),
];

/// Atmel's AT27C1024-45.
///
/// Its names are those of section 7 without the PLCC.
pub static AT27C1024_45: Description = Description {
    names: &[("AT27C1024-45PU", "40P6")],
    pins: PINS,
    supply: Some(SUPPLY),
    outputs: &[&eprom::OUTPUT],
    contents: CONTENTS,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[column(&[
        Row::at_most("tACC", Timing::AT27C1024_45.address_to_output),
        Row::at_most("tCE", Timing::AT27C1024_45.ce_to_output),
        Row::at_most("tOE", Timing::AT27C1024_45.oe_to_output),
        Row::at_most("tDF", Timing::AT27C1024_45.output_float),
        Row::at_least("tOH", Timing::AT27C1024_45.output_hold),
    ])],
};

/// Atmel's AT27C1024-70: a slower [`static@AT27C1024_45`].
pub static AT27C1024_70: Description = Description {
    names: &[("AT27C1024-70PU", "40P6")],
    pins: PINS,
    supply: Some(SUPPLY),
    outputs: &[&eprom::OUTPUT],
    contents: CONTENTS,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[column(&[
        Row::at_most("tACC", Timing::AT27C1024_70.address_to_output),
        Row::at_most("tCE", Timing::AT27C1024_70.ce_to_output),
        Row::at_most("tOE", Timing::AT27C1024_70.oe_to_output),
        Row::at_most("tDF", Timing::AT27C1024_70.output_float),
        Row::at_least("tOH", Timing::AT27C1024_70.output_hold),
    ])],
};

/// The nets of the chip's pins, from the net on each pin of [`PINS`] by name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins { address: ADDRESS.map(pin), data: DATA.map(pin), ce: pin("CE"), oe: pin("OE") }
}

#[cfg(test)]
mod tests;
