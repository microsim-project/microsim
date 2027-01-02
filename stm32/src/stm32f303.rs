//! The STM32F303xD/E, built from its description in `chips/f3`.
//!
//! RCC, FLASH, PWR, the GPIO ports, SYSCFG, EXTI, the DMAs, the CRC, the
//! watchdogs, the RTC, DBGMCU, the U(S)ARTs, TIM1 to TIM4, TIM6 to TIM8, TIM15
//! to TIM17, SPI1 to SPI4 and I2C1 to I2C3 have models. A peripheral without a
//! model stops the run when touched, naming the register.
//!
//! A board has to wire BOOT0, as the chip has no pull on it: to ground to boot
//! from the main flash. An open BOOT0 is a finding at each reset.
//!
//! Its core is a Cortex-M4, so it is built as a [`Mcu`], the ARMv7-M one.

use std::sync::OnceLock;

pub use microsim_arm::v7m::{Mcu, Standalone};

pub use crate::{Config, Param, Stop};
use crate::{Description, Error, Family};

/// The part that [`device`] is: the STM32F303 with 512 KiB of flash in an
/// LQFP64, as on the NUCLEO-F303RE.
pub const PART: &str = "STM32F303RET";

/// A part of the STM32F303xD/E, such as `"STM32F303RET"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::F3, &crate::f3::stm32f303xe()?, name)
}

/// The STM32F303xD/E as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
