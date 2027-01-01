//! The ATtiny427, built from its description in `chips/attiny1624`.
//!
//! It is the ATtiny1627 with 4 KB of flash.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny427 in a 24-pin VQFN, for up to 85
/// degrees.
pub const PART: &str = "ATtiny427-MU";

/// A part of the ATtiny427, such as `"ATtiny427-MF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1624_family::attiny427()?, name)
}

/// The ATtiny427 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
