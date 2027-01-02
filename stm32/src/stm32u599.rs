//! The STM32U599, built from its description in `chips/u5`.
//!
//! It is an [STM32U595](crate::stm32u595), whose module says what it has, with
//! the peripherals for a display: the [LTDC](crate::ltdc), the DSI, the GPU2D
//! with its DCACHE2, and the [GFXMMU](crate::gfxmmu). The packages with 208 and
//! 216 balls have the HSPI too, which [`hspi`](crate::octospi::hspi) models.
//!
//! The DSI, the GPU2D and DCACHE2 have no model. They stop the run when
//! touched, naming the register, as do UCPD1 and the TSC.

use std::sync::OnceLock;

pub use microsim_arm::v8m::{Mcu, Standalone};

pub use crate::{Config, Param, Stop};
use crate::{Description, Error, Family};

/// The part that [`device`] is: the STM32U599 in the TFBGA216, as the STM32U5A9
/// of the STM32U5A9J-DK.
pub const PART: &str = "STM32U599NJHQ";

/// A part of the STM32U599, such as `"STM32U599VJT"`. A Q at the end is for the
/// SMPS.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::U5, &crate::u5::stm32u599()?, name)
}

/// The STM32U599 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
