//! The PY32F031, built from its description in `chips/f0`.
//!
//! It has the memory of a PY32F030 with a faster clock, more timers and serial
//! interfaces, and the CORDIC. The model of each peripheral says what the
//! PY32F031's has of its own.

use std::sync::OnceLock;

pub use crate::{Config, Mcu, Param, Standalone, Stop};
use crate::{Description, Error, f0};

/// The part that [`device`] is: the PY32F031 with 64 KiB of flash and 8 KiB of
/// RAM in an LQFP48, whose pins carry every pad.
pub const PART: &str = "PY32F031C18T6";

/// A part of the PY32F031, such as `"PY32F031K18T6"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(f0::F031_FAMILY, &f0::py32f031()?, name)
}

/// The PY32F031 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
