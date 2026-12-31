//! The ATtiny1616, built from its description in `chips/attiny1614`.
//!
//! It is the ATtiny1614 with more pins.

use std::sync::OnceLock;

pub use super::device::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny1616 in a 20-lead SOIC, for up to 105
/// degrees.
pub const PART: &str = "ATtiny1616-SN";

/// A part of the ATtiny1616, such as `"ATtiny1616-MF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny1616()?, name)
}

/// The ATtiny1616 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
