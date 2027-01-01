//! The ATtiny414, built from its description in `chips/attiny1614`.
//!
//! It is the ATtiny416 in packages with 14 pins, and so without port C. The
//! alternative pins of its SPI are PA6 and PA7.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny414 in a 14-pin SOIC, for up to 105
/// degrees.
pub const PART: &str = "ATtiny414-SSN";

/// A part of the ATtiny414, such as `"ATtiny414-SSF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny414()?, name)
}

/// The ATtiny414 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
