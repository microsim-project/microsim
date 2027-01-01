//! The STM32U5A5, built from its description in `chips/u5`.
//!
//! It is an [STM32U595](crate::stm32u595), whose module says what it has, with
//! the AES, the SAES, the PKA and the two OTFDECs of the
//! [STM32U585](crate::stm32u585).

use std::sync::OnceLock;

pub use microsim_arm::v8m::{Mcu, Standalone};

pub use crate::{Config, Param, Stop};
use crate::{Description, Error, Family};

/// The part that [`device`] is: the STM32U5A5 in an LQFP144 with the SMPS, as
/// on the NUCLEO-U5A5ZJ-Q.
pub const PART: &str = "STM32U5A5ZJTQ";

/// A part of the STM32U5A5, such as `"STM32U5A5VJT"`. A Q at the end is for the
/// SMPS.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::U5, &crate::u5::stm32u5a5()?, name)
}

/// The STM32U5A5 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
