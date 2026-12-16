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
//! - When the address changes while the outputs show a word, they hold it
//!   for tOH and are then at levels nobody knows. They show the new word
//!   once tACC has passed since the address last changed, tCE since CE
//!   fell and tOE since OE fell.
//! - When CE or OE falls and turns the outputs on, they leave high
//!   impedance at once, at levels nobody knows until the word is valid, as
//!   figure 5-1 draws them.
//! - When CE or OE rises, the outputs hold the word for tOH, which is
//!   "from address, CE or OE, whichever occurred first", then are at levels
//!   nobody knows until tDF has passed, and float from then. On hardware
//!   they float somewhere in that time.
//! - While CE or OE floats or is at a level nobody knows, and the other
//!   does not turn the outputs off, they are driven to levels nobody knows.
//!   While an address input floats or is at a level nobody knows, so is
//!   the word that the outputs show.
//!
//! Programming needs 13 V on VPP, and the product identification 12 V on
//! A9 (table 5-1). The simulation has only logic levels, so neither can
//! happen, and the model has no pins for VPP and PGM.

use microsim_core::sim::net::NetId;
use microsim_core::sim::{Sim, Time};
use microsim_logic::package::Package;

use super::eprom;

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
}

/// What contention findings name the outputs by.
const DATA: [&str; 16] = [
    "AT27C1024 O0",
    "AT27C1024 O1",
    "AT27C1024 O2",
    "AT27C1024 O3",
    "AT27C1024 O4",
    "AT27C1024 O5",
    "AT27C1024 O6",
    "AT27C1024 O7",
    "AT27C1024 O8",
    "AT27C1024 O9",
    "AT27C1024 O10",
    "AT27C1024 O11",
    "AT27C1024 O12",
    "AT27C1024 O13",
    "AT27C1024 O14",
    "AT27C1024 O15",
];

/// Put an AT27C1024 on the board, holding `words`.
///
/// # Panics
///
/// If `words` is not [`WORDS`] long.
pub fn add(sim: &mut Sim, pins: Pins, timing: Timing, words: Vec<u16>) {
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

/// The pins of the AT27C1024's 40-lead PDIP: VCC on 40, GND on 11 and 30.
/// The model does not use VPP on 1, NC on 38 and PGM on 39.
pub const PACKAGE: Package =
    Package { pins: 40, vcc: 40, gnd: 11, second_vcc: None, second_gnd: Some(30) };

/// The nets of the chip's pins in [`PACKAGE`], from the net on each pin.
pub fn pinout(pin: impl Fn(u8) -> NetId) -> Pins {
    Pins {
        address: [21, 22, 23, 24, 25, 26, 27, 28, 29, 31, 32, 33, 34, 35, 36, 37].map(&pin),
        data: [19, 18, 17, 16, 15, 14, 13, 12, 10, 9, 8, 7, 6, 5, 4, 3].map(&pin),
        ce: pin(2),
        oe: pin(20),
    }
}

#[cfg(test)]
mod tests;
