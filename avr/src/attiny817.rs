//! The ATtiny817, built from its description in `chips/attiny1614`.
//!
//! It is the ATtiny1617 with less flash, EEPROM and SRAM, and with one each of
//! the ADC, the DAC, the analog comparator and timer/counter B.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny817 in a 24-pin VQFN, for up to 105
/// degrees.
pub const PART: &str = "ATtiny817-MN";

/// A part of the ATtiny817, such as `"ATtiny817-MF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny817()?, name)
}

/// The ATtiny817 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
