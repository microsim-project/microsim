//! The STM32G071, built from its description in `chips/g0`.
//!
//! A peripheral without a model stops the run when touched, naming the
//! register.

use std::sync::OnceLock;

use crate::{Description, Error, Family};

pub use crate::{Config, Mcu, Standalone, StartUp, Stop};

/// The part that [`device`] is: the STM32G071 with 128 KiB of flash in an
/// LQFP64, as on the NUCLEO-G071RB.
pub const PART: &str = "STM32G071RBT";

/// A part of the STM32G071, such as `"STM32G071KBU"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::G0, &crate::g0::stm32g071()?, name)
}

/// The STM32G071 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
