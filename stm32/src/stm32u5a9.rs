//! The STM32U5A9, built from its description in `chips/u5`.
//!
//! It is an [STM32U599](crate::stm32u599), whose module says what it has, with
//! the AES, the SAES, the PKA and the two OTFDECs of the
//! [STM32U585](crate::stm32u585).

use std::sync::OnceLock;

pub use microsim_arm::v8m::{Mcu, Standalone};

pub use crate::{Config, Param, Stop};
use crate::{Description, Error, Family};

/// The part that [`device`] is: the STM32U5A9 in the TFBGA216, as on the
/// STM32U5A9J-DK.
pub const PART: &str = "STM32U5A9NJHQ";

/// A part of the STM32U5A9, such as `"STM32U5A9VJT"`. A Q at the end is for the
/// SMPS.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::U5, &crate::u5::stm32u5a9()?, name)
}

/// The STM32U5A9 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
