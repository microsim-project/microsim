//! The ATtiny824, built from its description in `chips/attiny1624`.
//!
//! It is the ATtiny1624 with 8 KB of flash.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny824 in a 14-pin SOIC, for up to 85
/// degrees.
pub const PART: &str = "ATtiny824-SSU";

/// A part of the ATtiny824, such as `"ATtiny824-XF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1624_family::attiny824()?, name)
}

/// The ATtiny824 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
