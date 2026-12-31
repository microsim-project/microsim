//! The ATtiny1614, built from its description in `chips/attiny1614`.
//!
//! It has the AVRxt core of [`crate::xt`], and peripherals that have nothing in
//! common with those of the classic AVRs.

use std::sync::OnceLock;

pub use super::device::Error;
pub use super::xt::Description;
pub use super::xt::chip::{Config, Mcu, Memory, Processor, Standalone};

/// The part that [`device`] is: the ATtiny1614 in a 14-lead SOIC, for up to
/// 105 degrees.
pub const PART: &str = "ATtiny1614-SSN";

/// A part of the ATtiny1614, such as `"ATtiny1614-SSF"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&super::attiny1614_family::attiny1614()?, name)
}

/// The ATtiny1614 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
