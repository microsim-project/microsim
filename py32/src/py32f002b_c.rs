//! The PY32F002B-C, built from its description in `chips/f0`.

use std::sync::OnceLock;

pub use crate::{Config, Mcu, Param, Standalone, Stop};
use crate::{Description, Error, f0};

/// The part that [`device`] is: the PY32F002B-C in a TSSOP20.
pub const PART: &str = "PY32F002BF15P6-C";

/// A part of the PY32F002B-C, such as `"PY32F002BW15S7-C"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(f0::F002B_C_FAMILY, &f0::py32f002b_c()?, name)
}

/// The PY32F002B-C as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
