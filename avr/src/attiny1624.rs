//! The ATtiny1624, built from its description in `chips/attiny1624`.
//!
//! It is the chip of the tinyAVR 2-series with 16 KB of flash and 14 pins.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny1624 in a 14-pin SOIC, for up to 85
/// degrees.
pub const PART: &str = "ATtiny1624-SSU";

/// A part of the ATtiny1624, such as `"ATtiny1624-XF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1624_family::attiny1624()?, name)
}

/// The ATtiny1624 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
