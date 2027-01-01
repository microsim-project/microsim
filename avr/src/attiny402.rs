//! The ATtiny402, built from its description in `chips/attiny1614`.
//!
//! It is the ATtiny406 in a package with 8 pins, and so without the ports B and
//! C. Some signals are on other pins than there.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny402 in an 8-pin SOIC, for up to 105
/// degrees.
pub const PART: &str = "ATtiny402-SSN";

/// A part of the ATtiny402, such as `"ATtiny402-SSF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny402()?, name)
}

/// The ATtiny402 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
