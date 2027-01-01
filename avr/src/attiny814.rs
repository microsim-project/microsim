//! The ATtiny814, built from its description in `chips/attiny1614`.
//!
//! It is the ATtiny817 in packages with 14 pins, and so without port C.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny814 in a 14-pin SOIC, for up to 105
/// degrees.
pub const PART: &str = "ATtiny814-SSN";

/// A part of the ATtiny814, such as `"ATtiny814-SSF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny814()?, name)
}

/// The ATtiny814 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
