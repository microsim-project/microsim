//! The ATtiny3217, built from its description in `chips/attiny1614`.
//!
//! It is the ATtiny1617 with more flash.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny3217 in a 24-pin VQFN, for up to 105
/// degrees.
pub const PART: &str = "ATtiny3217-MN";

/// A part of the ATtiny3217, such as `"ATtiny3217-MF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny3217()?, name)
}

/// The ATtiny3217 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
