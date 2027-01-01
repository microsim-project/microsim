//! The M27C322: a 2M × 16 EPROM, read here only.
//!
//! Written from ST's M27C322 datasheet, revision 3, March 2006. Other
//! makers' 27C322 behave much the same, with their own timing.
//!
//! While E and GVPP are low, the outputs show the word at A0 to A20. While
//! GVPP is high, they are at high impedance, and while E is high, the chip
//! is on standby with its outputs at high impedance "independent of the
//! GVPP input" (sections 2.1 and 2.2, table 2).
//!
//! The datasheet gives only the longest times of a read (table 9, figure
//! 6), so the model is as slow as it allows, and shows what it does not
//! know as levels nobody knows:
//!
//! - When the address changes while the outputs show a word, they hold it for
//!   tAXQX and are then at levels nobody knows. They show the new word once
//!   tAVQV has passed since the address last changed, tELQV since E fell and
//!   tGLQV since GVPP fell.
//! - When E or GVPP falls and turns the outputs on, they leave high impedance
//!   at once, at levels nobody knows until the word is valid.
//! - When E or GVPP rises, the outputs are at levels nobody knows until tEHQZ
//!   or tGHQZ has passed, and float from then. Both have a minimum of 0 ns, so
//!   the word may go at once. On hardware they float somewhere in that time.
//! - While E or GVPP floats or is at a level nobody knows, and the other does
//!   not turn the outputs off, they are driven to levels nobody knows. While an
//!   address input floats or is at a level nobody knows, so is the word that
//!   the outputs show.
//!
//! Programming needs 12 V on GVPP, and the electronic signature 12 V on A9
//! (sections 2.5 and 2.9). The simulation has only logic levels, so neither
//! can happen.

use microsim_core::param::{Parameters, Row, Table};
use microsim_core::part::Document;
use microsim_core::sim::net::NetId;
use microsim_core::sim::{Builder, Time};
use microsim_core::units::Voltage;

use super::eprom;
use crate::description::{Column, Contents, Description, Supply};

/// How many words the chip holds.
pub const WORDS: usize = 1 << 21;

/// The nets the chip's pins are on, by the names of the datasheet's
/// table 1.
#[derive(Clone, Copy, Debug)]
pub struct Pins {
    /// A0 to A20, A0 the least significant.
    pub address: [NetId; 21],
    /// Q0 to Q15, Q0 the least significant.
    pub data: [NetId; 16],
    /// E, chip enable, active low.
    pub e: NetId,
    /// GVPP, output enable and program supply, active low.
    pub g: NetId,
}

/// The times of a read, from the read mode AC characteristics of table 9.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// tAVQV, address valid to output valid, at most.
    pub address_to_output: Time,
    /// tELQV, chip enable low to output valid, at most.
    pub e_to_output: Time,
    /// tGLQV, output enable low to output valid, at most.
    pub g_to_output: Time,
    /// tEHQZ and tGHQZ, chip or output enable high to output Hi-Z, at most.
    pub output_float: Time,
    /// tAXQX, address transition to output transition, at least.
    pub output_hold: Time,
}

impl Timing {
    /// The M27C322-80.
    pub const M27C322_80: Timing = Timing {
        address_to_output: Time::from_ns(80),
        e_to_output: Time::from_ns(80),
        g_to_output: Time::from_ns(40),
        output_float: Time::from_ns(40),
        output_hold: Time::from_ns(5),
    };

    /// The M27C322-100.
    pub const M27C322_100: Timing = Timing {
        address_to_output: Time::from_ns(100),
        e_to_output: Time::from_ns(100),
        g_to_output: Time::from_ns(50),
        output_float: Time::from_ns(40),
        output_hold: Time::from_ns(5),
    };

    /// The times of one part, whose `parameters` are of a description in this
    /// module, for the component that `sim` builds.
    fn of(parameters: &Parameters, sim: &Builder) -> Timing {
        let time = |symbol| parameters.time(symbol, sim);
        Timing {
            address_to_output: time("tAVQV"),
            e_to_output: time("tELQV"),
            g_to_output: time("tGLQV"),
            output_float: time("tEHQZ,tGHQZ"),
            output_hold: time("tAXQX"),
        }
    }
}

/// The names of the address pins.
const ADDRESS: [&str; 21] = [
    "A0", "A1", "A2", "A3", "A4", "A5", "A6", "A7", "A8", "A9", "A10", "A11", "A12", "A13", "A14",
    "A15", "A16", "A17", "A18", "A19", "A20",
];

/// The names of the outputs.
const DATA: [&str; 16] = [
    "Q0", "Q1", "Q2", "Q3", "Q4", "Q5", "Q6", "Q7", "Q8", "Q9", "Q10", "Q11", "Q12", "Q13", "Q14",
    "Q15",
];

/// Put an M27C322 on the board, holding `words`.
///
/// # Panics
///
/// If `words` is not [`WORDS`] long.
pub fn add(sim: &mut Builder, pins: Pins, timing: Timing, words: Vec<u16>) {
    assert_eq!(words.len(), WORDS, "an M27C322 holds 2097152 words");
    let pins = eprom::Pins { address: pins.address, data: pins.data, ce: pins.e, oe: pins.g };
    let timing = eprom::Timing {
        address_to_output: timing.address_to_output,
        ce_to_output: timing.e_to_output,
        oe_to_output: timing.g_to_output,
        output_float: timing.output_float,
        output_hold: timing.output_hold,
        hold_after_disable: false,
    };
    eprom::add(sim, pins, DATA, timing, words);
}

/// The pins of its DIP packages, from figure 2.
const PINS: &[&str] = &[
    "A18", "A17", "A7", "A6", "A5", "A4", "A3", "A2", "A1", "A0", "E", "VSS", "GVPP", "Q0", "Q8",
    "Q1", "Q9", "Q2", "Q10", "Q3", "Q11", "VCC", "Q4", "Q12", "Q5", "Q13", "Q6", "Q14", "Q7",
    "Q15", "VSS", "A20", "A16", "A15", "A14", "A13", "A12", "A11", "A10", "A9", "A8", "A19",
];

/// The supply of table 9, note 1.
const SUPPLY: Supply = Supply { gnd: "VSS", ..Supply::vcc_to_gnd(4_500, 5_000, 5_500) };

/// What it holds. Section 2.5: "When delivered (and after each erasure for UV
/// EPROM), all bits of the M27C322 are in the '1' state."
const CONTENTS: Option<Contents> = Some(Contents { bytes: 2 * WORDS, new: Some(0xff) });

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
    "M27C322",
    "3",
    "M27C322 32 Mbit (2Mb x16) UV EPROM and OTP EPROM, datasheet",
    "https://datasheet.octopart.com/M27C322-100F1-STMicroelectronics-datasheet-84247.pdf",
)];

/// What the symbols of the parameters stand for.
const SYMBOLS: &[(&str, &str)] = &[
    ("tAVQV", "Delay from the address to the outputs valid"),
    ("tELQV", "Delay from E low to the outputs valid"),
    ("tGLQV", "Delay from G low to the outputs valid"),
    ("tEHQZ,tGHQZ", "Delay from E or G high to the outputs released"),
    ("tAXQX", "Time that the outputs hold their levels after a change of the address"),
];

/// ST's M27C322-80.
///
/// Its names follow the scheme of table 15. The datasheet does not say which of
/// them were sold.
pub static M27C322_80: Description = Description {
    names: &[
        ("M27C322-80F1", "FDIP42W"),
        ("M27C322-80F3", "FDIP42W"),
        ("M27C322-80F6", "FDIP42W"),
        ("M27C322-80B1", "PDIP42"),
        ("M27C322-80B3", "PDIP42"),
        ("M27C322-80B6", "PDIP42"),
        ("M27C322-80S1", "SDIP42"),
        ("M27C322-80S3", "SDIP42"),
        ("M27C322-80S6", "SDIP42"),
    ],
    pins: PINS,
    supply: Some(SUPPLY),
    outputs: &[&eprom::OUTPUT],
    contents: CONTENTS,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[column(&[
        Row::at_most("tAVQV", Timing::M27C322_80.address_to_output),
        Row::at_most("tELQV", Timing::M27C322_80.e_to_output),
        Row::at_most("tGLQV", Timing::M27C322_80.g_to_output),
        Row::between("tEHQZ,tGHQZ", Time::ZERO, Timing::M27C322_80.output_float),
        Row::at_least("tAXQX", Timing::M27C322_80.output_hold),
    ])],
};

/// ST's M27C322-100: a slower [`static@M27C322_80`].
pub static M27C322_100: Description = Description {
    names: &[
        ("M27C322-100F1", "FDIP42W"),
        ("M27C322-100F3", "FDIP42W"),
        ("M27C322-100F6", "FDIP42W"),
        ("M27C322-100B1", "PDIP42"),
        ("M27C322-100B3", "PDIP42"),
        ("M27C322-100B6", "PDIP42"),
        ("M27C322-100S1", "SDIP42"),
        ("M27C322-100S3", "SDIP42"),
        ("M27C322-100S6", "SDIP42"),
    ],
    pins: PINS,
    supply: Some(SUPPLY),
    outputs: &[&eprom::OUTPUT],
    contents: CONTENTS,
    documents: DOCUMENTS,
    symbols: SYMBOLS,
    columns: &[column(&[
        Row::at_most("tAVQV", Timing::M27C322_100.address_to_output),
        Row::at_most("tELQV", Timing::M27C322_100.e_to_output),
        Row::at_most("tGLQV", Timing::M27C322_100.g_to_output),
        Row::between("tEHQZ,tGHQZ", Time::ZERO, Timing::M27C322_100.output_float),
        Row::at_least("tAXQX", Timing::M27C322_100.output_hold),
    ])],
};

/// The nets of the chip's pins, from the net on each pin of [`PINS`] by name.
fn pinout(pin: &dyn Fn(&str) -> NetId) -> Pins {
    Pins { address: ADDRESS.map(pin), data: DATA.map(pin), e: pin("E"), g: pin("GVPP") }
}

#[cfg(test)]
mod tests;
