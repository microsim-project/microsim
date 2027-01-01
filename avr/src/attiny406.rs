//! The ATtiny406, built from its description in `chips/attiny1614`.
//!
//! It is the ATtiny806 with less memory, and without the window of the
//! auto-baud modes of the USART.

use std::sync::OnceLock;

pub use super::error::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny406 in a 20-pin VQFN, for up to 105
/// degrees.
pub const PART: &str = "ATtiny406-MN";

/// A part of the ATtiny406, such as `"ATtiny406-SN"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny406()?, name)
}

/// The ATtiny406 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
