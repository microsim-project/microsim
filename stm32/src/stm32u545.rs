//! The STM32U545, built from its description in `chips/u5`.
//!
//! RCC, PWR, the flash interface, the ICACHE, RAMCFG, the GPIO ports, SYSCFG,
//! EXTI, DBGMCU, the U(S)ARTs, LPUART1, SPI1 to SPI3, I2C1 to I2C4, TIM1 to
//! TIM8, TIM15 to TIM17, LPTIM1 to LPTIM4, GPDMA1, LPDMA1, the RTC, TAMP, the
//! IWDG, the WWDG, the CRC, the CRS, the CORDIC, the FMAC, the HASH, the AES,
//! the SAES, the PKA, the RNG, OCTOSPI1, OTFDEC1, DCACHE1, ADC1, ADC4, COMP1,
//! DAC1, OPAMP1, the USB as a device and a host, FDCAN1, SDMMC1, SAI1, ADF1,
//! MDF1, the DCMI, the PSSI, the delay blocks and VREFBUF have models. The
//! other peripherals have none, and stop the run when touched, naming the
//! register. So does the bootloader.
//!
//! It has all the low-power modes: Sleep, Stop 0 to Stop 3, Standby and
//! Shutdown. Its pin NRST resets it, and is low during a reset of its own (see
//! [`crate::reset`]).
//!
//! Its core is a Cortex-M33, so it is built as a [`Mcu`], the ARMv8-M one.
//! It has the MPU. TrustZone is off as shipped, and then the addresses for
//! secure code are a fault. A test turns it on with the option TZEN: see
//! [`crate::trustzone`].

use std::sync::OnceLock;

pub use microsim_arm::v8m::{Mcu, Standalone};

pub use crate::{Config, Param, Stop};
use crate::{Description, Error, Family};

/// The part that [`device`] is: the STM32U545 with 512 KiB of flash in an
/// LQFP64 with the SMPS, as on the NUCLEO-U545RE-Q.
pub const PART: &str = "STM32U545RETQ";

/// A part of the STM32U545, such as `"STM32U545RETQ"`. A Q at the end is for
/// the SMPS.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::U5, &crate::u5::stm32u545()?, name)
}

/// The STM32U545 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod gpio_tests;
#[cfg(test)]
pub(crate) mod nrst_tests;
#[cfg(test)]
mod package_tests;
#[cfg(test)]
mod tests;
