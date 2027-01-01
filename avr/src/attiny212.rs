//! The ATtiny212, built from its description in `chips/attiny1614`.
//!
//! It is the ATtiny412 with half the flash, EEPROM and SRAM.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny212 in an 8-pin SOIC, for up to 105
/// degrees.
pub const PART: &str = "ATtiny212-SSN";

/// A part of the ATtiny212, such as `"ATtiny212-SSF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny212()?, name)
}

/// The ATtiny212 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
