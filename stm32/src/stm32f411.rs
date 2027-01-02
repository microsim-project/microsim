//! The STM32F411xE, built from its description in `chips/f4`.
//!
//! RCC, PWR, the flash interface, the GPIO ports, SYSCFG, EXTI, the timers, the
//! ADC, the RTC, the watchdogs, the CRC, DBGMCU, the USARTs, the SPIs, the I2Cs
//! and the DMA controllers have models. The other peripherals have none, and
//! stop the run when touched, naming the register.
//!
//! A board has to wire BOOT0, as the chip has no pull on it: to ground to boot
//! from the main flash. An open BOOT0 is a finding at each reset. So is an open
//! PB2, which is BOOT1, while BOOT0 is high.
//!
//! Its core is a Cortex-M4, so it is built as a [`Mcu`], the ARMv7-M one.

use std::sync::OnceLock;

pub use microsim_arm::v7m::{Mcu, Standalone};

pub use crate::{Config, Param, Stop};
use crate::{Description, Error, Family};

/// The part that [`device`] is: the STM32F411 with 512 KiB of flash in an
/// LQFP64, as on the NUCLEO-F411RE.
pub const PART: &str = "STM32F411RET";

/// A part of the STM32F411xE, such as `"STM32F411RET"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::F4, &crate::f4::stm32f411xe()?, name)
}

/// The STM32F411xE as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;

#[cfg(test)]
mod serial_tests;

#[cfg(test)]
mod system_tests;

#[cfg(test)]
mod timer_tests;
