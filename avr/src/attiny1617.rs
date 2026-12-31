//! The ATtiny1617, built from its description in `chips/attiny1614`.
//!
//! It is the ATtiny1614 with more pins.

use std::sync::OnceLock;

pub use super::device::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny1617 in a 24-pin VQFN, for up to 105
/// degrees.
pub const PART: &str = "ATtiny1617-MN";

/// A part of the ATtiny1617, such as `"ATtiny1617-MF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny1617()?, name)
}

/// The ATtiny1617 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
