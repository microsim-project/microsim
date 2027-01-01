//! The ATtiny1626, built from its description in `chips/attiny1624`.
//!
//! It is the ATtiny1624 with more pins, PORTC among them.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny1626 in a 20-pin VQFN, for up to 85
/// degrees.
pub const PART: &str = "ATtiny1626-MU";

/// A part of the ATtiny1626, such as `"ATtiny1626-XF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1624_family::attiny1626()?, name)
}

/// The ATtiny1626 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
