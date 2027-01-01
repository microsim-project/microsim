//! The ATtiny424, built from its description in `chips/attiny1624`.
//!
//! It is the ATtiny1624 with 4 KB of flash.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny424 in a 14-pin SOIC, for up to 85
/// degrees.
pub const PART: &str = "ATtiny424-SSU";

/// A part of the ATtiny424, such as `"ATtiny424-XF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1624_family::attiny424()?, name)
}

/// The ATtiny424 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
