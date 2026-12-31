//! The PY32F021, built from its description in `chips/f0`.
//!
//! It is a PY32F031 without the LCD controller, the LSE, I2C2 and USART3, and
//! for a VCC of 2.0 to 3.6 V. The models are the PY32F031's.
//!
//! What Puya says of the PY32F031 alone holds here too: the errata of its
//! application note AN1038, and that the CPU stops if it runs code from the
//! SRAM while the flash is busy.
//!
//! The datasheet has pin functions for I2C2, which the reference manual does
//! not have. Selecting one is a fault.
// TODO: check on hardware: whether I2C2 and the LSE are there, and whether
// AN1038 holds.

use std::sync::OnceLock;

pub use crate::{Config, Mcu, Param, Standalone, Stop};
use crate::{Description, Error, f0};

/// The part that [`device`] is, the only one: the PY32F021 with 64 KiB of flash
/// and 8 KiB of RAM in a QFN28.
pub const PART: &str = "PY32F021G18U6";

/// A part of the PY32F021, `"PY32F021G18U6"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(f0::F021_FAMILY, &f0::py32f021()?, name)
}

/// The PY32F021 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
