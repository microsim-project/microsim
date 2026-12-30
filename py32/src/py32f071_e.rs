//! The PY32F071-E, built from its description in `chips/f0`.
//!
//! Its peripherals are the PY32F071's, with what the PY32F040-E's have of their
//! own. The model of each says what that is.

use std::sync::OnceLock;

pub use crate::{Config, Mcu, Param, Standalone, Stop};
use crate::{Description, Error, f0};

/// The part that [`device`] is: the PY32F071-E with 128 KiB of flash and 16 KiB
/// of RAM in an LQFP64, whose pins carry every pad.
pub const PART: &str = "PY32F071R1BT7-E";

/// A part of the PY32F071-E, such as `"PY32F071C1BT7-E"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(f0::F040_E_FAMILY, &f0::py32f071_e()?, name)
}

/// The PY32F071-E as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
