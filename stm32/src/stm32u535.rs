//! The STM32U535, built from its description in `chips/u5`.
//!
//! It is the [STM32U545](crate::stm32u545) without the AES, the SAES, the PKA
//! and OTFDEC1, and with 128, 256 or 512 KiB of flash. What that chip's module
//! says of the peripherals, the low-power modes, the core and TrustZone holds
//! for this one.

use std::sync::OnceLock;

pub use microsim_arm::v8m::{Mcu, Standalone};

pub use crate::{Config, Param, Stop};
use crate::{Description, Error, Family};

/// The part that [`device`] is: the STM32U535 with 512 KiB of flash in an
/// LQFP64 with the SMPS.
pub const PART: &str = "STM32U535RETQ";

/// A part of the STM32U535, such as `"STM32U535RBTQ"`. A Q at the end is for
/// the SMPS.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::U5, &crate::u5::stm32u535()?, name)
}

/// The STM32U535 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
