//! The STM32U575, built from its description in `chips/u5`.
//!
//! It is the [STM32U585](crate::stm32u585) without the AES, the SAES, the PKA
//! and the OTFDECs, and with 1 or 2 MiB of flash. What that chip's module says
//! of the peripherals, the low-power modes, the core and TrustZone holds for
//! this one.

use std::sync::OnceLock;

pub use microsim_arm::v8m::{Mcu, Standalone};

pub use crate::{Config, Param, Stop};
use crate::{Description, Error, Family};

/// The part that [`device`] is: the STM32U575 with 2 MiB of flash in an LQFP144
/// with the SMPS, as on the NUCLEO-U575ZI-Q.
pub const PART: &str = "STM32U575ZITQ";

/// A part of the STM32U575, such as `"STM32U575CGU"`. A Q at the end is for the
/// SMPS.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::U5, &crate::u5::stm32u575()?, name)
}

/// The STM32U575 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
