//! The ATtiny417, built from its description in `chips/attiny1614`.
//!
//! It is the ATtiny817 with less flash and SRAM.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny417 in a 24-pin VQFN, for up to 105
/// degrees.
pub const PART: &str = "ATtiny417-MN";

/// A part of the ATtiny417, such as `"ATtiny417-MF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny417()?, name)
}

/// The ATtiny417 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
