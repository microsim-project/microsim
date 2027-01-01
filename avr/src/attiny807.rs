//! The ATtiny807, built from its description in `chips/attiny1614`.
//!
//! It is the ATtiny817 without the TCD, the DAC, the crystal oscillator and
//! half of the event channels.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny807 in a 24-pin VQFN, for up to 105
/// degrees.
pub const PART: &str = "ATtiny807-MN";

/// A part of the ATtiny807, such as `"ATtiny807-MF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny807()?, name)
}

/// The ATtiny807 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
