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
//! - When the address changes while the outputs show a word, they hold it
//!   for tAXQX and are then at levels nobody knows. They show the new word
//!   once tAVQV has passed since the address last changed, tELQV since E
//!   fell and tGLQV since GVPP fell.
//! - When E or GVPP falls and turns the outputs on, they leave high
//!   impedance at once, at levels nobody knows until the word is valid.
//! - When E or GVPP rises, the outputs are at levels nobody knows until
//!   tEHQZ or tGHQZ has passed, and float from then. Both have a minimum of
//!   0 ns, so the word may go at once. On hardware they float somewhere in
//!   that time.
//! - While E or GVPP floats or is at a level nobody knows, and the other
//!   does not turn the outputs off, they are driven to levels nobody knows.
//!   While an address input floats or is at a level nobody knows, so is
//!   the word that the outputs show.
//!
//! Programming needs 12 V on GVPP, and the electronic signature 12 V on A9
//! (sections 2.5 and 2.9). The simulation has only logic levels, so neither
//! can happen.

use microsim_core::sim::net::NetId;
use microsim_core::sim::{Sim, Time};
use microsim_logic::package::Package;

use super::eprom;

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
}

/// What contention findings name the outputs by.
const DATA: [&str; 16] = [
    "M27C322 Q0",
    "M27C322 Q1",
    "M27C322 Q2",
    "M27C322 Q3",
    "M27C322 Q4",
    "M27C322 Q5",
    "M27C322 Q6",
    "M27C322 Q7",
    "M27C322 Q8",
    "M27C322 Q9",
    "M27C322 Q10",
    "M27C322 Q11",
    "M27C322 Q12",
    "M27C322 Q13",
    "M27C322 Q14",
    "M27C322 Q15",
];

/// Put an M27C322 on the board, holding `words`.
///
/// # Panics
///
/// If `words` is not [`WORDS`] long.
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing, words: Vec<u16>) {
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

/// The pins of the M27C322's FDIP42W, PDIP42 and SDIP42 packages: VCC on
/// 22, VSS on 12 and 31.
pub const PACKAGE: Package =
    Package { pins: 42, vcc: 22, gnd: 12, second_vcc: None, second_gnd: Some(31) };

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        address: [10, 9, 8, 7, 6, 5, 4, 3, 41, 40, 39, 38, 37, 36, 35, 34, 33, 2, 1, 42, 32]
            .map(&pin),
        data: [14, 16, 18, 20, 23, 25, 27, 29, 15, 17, 19, 21, 24, 26, 28, 30].map(&pin),
        e: pin(11),
        g: pin(13),
    }
}

#[cfg(test)]
mod tests;
