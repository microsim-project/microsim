//! The ATtiny3224, built from its description in `chips/attiny1624`.
//!
//! It is the ATtiny1624 with 32 KB of flash.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny3224 in a 14-pin SOIC, for up to 85
/// degrees.
pub const PART: &str = "ATtiny3224-SSU";

/// A part of the ATtiny3224, such as `"ATtiny3224-XF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1624_family::attiny3224()?, name)
}

/// The ATtiny3224 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
