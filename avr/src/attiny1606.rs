//! The ATtiny1606, built from its description in `chips/attiny1614`.
//!
//! It is the ATtiny806 with twice the memories.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny1606 in a 20-pin VQFN, for up to 105
/// degrees.
pub const PART: &str = "ATtiny1606-MN";

/// A part of the ATtiny1606, such as `"ATtiny1606-SN"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny1606()?, name)
}

/// The ATtiny1606 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
