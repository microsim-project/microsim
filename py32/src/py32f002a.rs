//! The PY32F002A, built from its description in `chips/f0`.

use std::sync::OnceLock;

use crate::{Description, Error, f0};

pub use crate::{Config, Mcu, Param, Standalone, Stop};

/// The part that [`device`] is: the PY32F002A in a TSSOP20.
pub const PART: &str = "PY32F002AF15P6";

/// A part of the PY32F002A, such as `"PY32F002AW15S6"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(f0::F002A_FAMILY, &f0::py32f002a()?, name)
}

/// The PY32F002A as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
