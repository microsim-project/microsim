//! The ATtiny3216, built from its description in `chips/attiny1614`.
//!
//! It is the ATtiny1616 with more flash.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny3216 in a 20-lead SOIC, for up to 105
/// degrees.
pub const PART: &str = "ATtiny3216-SN";

/// A part of the ATtiny3216, such as `"ATtiny3216-SF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny3216()?, name)
}

/// The ATtiny3216 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
