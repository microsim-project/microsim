//! The PY32L020, built from its description in `chips/f0`.

use std::sync::OnceLock;

pub use crate::{Config, Mcu, Param, Standalone, Stop};
use crate::{Description, Error, f0};

/// The part that [`device`] is: the PY32L020 in a TSSOP20.
pub const PART: &str = "PY32L020F15P7";

/// A part of the PY32L020, such as `"PY32L020W15S7"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(f0::L020_FAMILY, &f0::py32l020()?, name)
}

/// The PY32L020 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
