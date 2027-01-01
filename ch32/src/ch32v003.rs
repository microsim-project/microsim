//! The CH32V003, built from its description in `chips/v003`.
//!
//! The chip starts in the user's flash. As shipped, the option START_MODE has
//! it start in the factory's boot loader (reference manual V1.9 table 16-4),
//! which no document describes and which has no model. With another boot loader
//! in its place, which [`Config::boot_loader`] puts there, the chip starts as
//! START_MODE says.
// TODO: measure on hardware when the user's program starts after a reset, and
// in what state the boot loader leaves the chip.

use std::sync::OnceLock;

pub use crate::{Config, Mcu, Param, Standalone, Stop};
use crate::{Description, Error, v003};

/// The part that [`device`] is: the CH32V003 in a TSSOP20.
pub const PART: &str = "CH32V003F4P6";

/// A part of the CH32V003, such as `"CH32V003J4M6"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(v003::FAMILY, &v003::ch32v003()?, name)
}

/// The CH32V003 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
