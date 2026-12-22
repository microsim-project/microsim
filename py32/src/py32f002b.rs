//! The PY32F002B, built from its description in `chips/f0`.

use std::sync::OnceLock;

pub use crate::{Config, Mcu, Param, Standalone, Stop};
use crate::{Description, Error, f0};

/// The part that [`device`] is: the PY32F002B in a TSSOP20.
pub const PART: &str = "PY32F002BF15P6";

/// A part of the PY32F002B, such as `"PY32F002BW15S6"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(f0::F002B_FAMILY, &f0::py32f002b()?, name)
}

/// The PY32F002B as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
