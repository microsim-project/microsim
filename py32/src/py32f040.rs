//! The PY32F040, built from its description in `chips/f0`.

use std::sync::OnceLock;

pub use crate::{Config, Mcu, Param, Standalone, Stop};
use crate::{Description, Error, f0};

/// The part that [`device`] is: the PY32F040 with 128 KiB of flash and 16 KiB
/// of RAM in an LQFP64, whose pins carry every pad.
pub const PART: &str = "PY32F040R1BT6";

/// A part of the PY32F040, such as `"PY32F040C1BT6"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(f0::F040_FAMILY, &f0::py32f040()?, name)
}

/// The PY32F040 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
