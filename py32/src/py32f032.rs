//! The PY32F032, built from its description in `chips/f0`.
//!
//! It has the memory of a PY32F030 with a PLL that multiplies up to 72 MHz,
//! deep low-power regulators, op-amps, plain UARTs and an LPUART. Its versions
//! A and B are parts of their own: those of version B end in `-B`. Version A's
//! HSI only runs at 8 MHz, and version B has no low-power run mode. The model
//! of each peripheral says what the PY32F032's has of its own.

use std::sync::OnceLock;

pub use crate::{Config, Mcu, Param, Standalone, Stop};
use crate::{Description, Error, f0};

/// The part that [`device`] is: the PY32F032 of version A with 64 KiB of flash
/// and 8 KiB of RAM in an LQFP32.
pub const PART: &str = "PY32F032K28T7";

/// A part of the PY32F032, such as `"PY32F032F18U7"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(f0::F032_FAMILY, &f0::py32f032()?, name)
}

/// The PY32F032 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
