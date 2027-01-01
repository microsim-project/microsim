//! The ATtiny827, built from its description in `chips/attiny1624`.
//!
//! It is the ATtiny1627 with 8 KB of flash.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny827 in a 24-pin VQFN, for up to 85
/// degrees.
pub const PART: &str = "ATtiny827-MU";

/// A part of the ATtiny827, such as `"ATtiny827-MF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1624_family::attiny827()?, name)
}

/// The ATtiny827 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
