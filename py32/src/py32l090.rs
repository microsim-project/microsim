//! The PY32L090, built from its description in `chips/f0`.
//!
//! It is the low-power chip of the series, with 256 KB of flash in two banks
//! with an error-correcting code, 32 KB of SRAM with parity, an MSI of 2 MHz, a
//! backup domain on VBAT, a Standby mode and seven channels of DMA. The model
//! of each peripheral says what the PY32L090's has of its own.

use std::sync::OnceLock;

pub use crate::{Config, Mcu, Param, Standalone, Stop};
use crate::{Description, Error, f0};

/// The part that [`device`] is: the PY32L090 with 256 KiB of flash and 32 KiB
/// of RAM in an LQFP64.
pub const PART: &str = "PY32L090R2CT7";

/// A part of the PY32L090, such as `"PY32L090K1BU7"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(f0::L090_FAMILY, &f0::py32l090()?, name)
}

/// The PY32L090 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
