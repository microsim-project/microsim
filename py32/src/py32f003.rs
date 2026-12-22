//! The PY32F003, built from its description in `chips/f0`.

use std::sync::OnceLock;

use crate::{Description, Error, f0};

pub use crate::{Config, Mcu, Param, Standalone, Stop};

/// The part that [`device`] is: the PY32F003 with 64 KiB of flash and 8 KiB
/// of RAM in a TSSOP20 with pinout 1.
pub const PART: &str = "PY32F003F18P6";

/// A part of the PY32F003, such as `"PY32F003W16S6"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(f0::F003_FAMILY, &f0::py32f003()?, name)
}

/// The PY32F003 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
