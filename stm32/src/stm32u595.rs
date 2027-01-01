//! The STM32U595, built from its description in `chips/u5`.
//!
//! It is a larger [STM32U575](crate::stm32u575), whose module and that of the
//! [STM32U545](crate::stm32u545) say more of the peripherals, the low-power
//! modes, the core and TrustZone. It has up to 4 MiB of flash, 2.5 MiB of SRAM,
//! with SRAM5, a larger cache for data, and USART6, I2C5, I2C6 and ADC2, with
//! the dual modes of the ADCs, besides. In place of the OTG_FS it has the
//! OTG_HS, whose model is for full speed: see [`otg::hs`](crate::otg::hs). No package has
//! pins of port J.
//!
//! UCPD1 and the TSC have no model, and stop the run when touched, naming the
//! register. An access to HSPI1 is to an address without anything, as the chip
//! does not have it: DS13633 rev 3 table 2 has it for the STM32U599 alone,
//! where RM0456 rev 7 table 262 has it for both.
//!
//! The errata sheet is ES0553 rev 6, and [`Config::revision`] selects a
//! revision, X or W. Without a model are what depends on the temperature or the
//! supplies (sections 2.2.5 and 2.2.8), the spurious unlock of the MSI's PLL
//! (2.2.14) and the DCACHE or the delay blocks after Stop modes (2.5.14).

use std::sync::OnceLock;

pub use microsim_arm::v8m::{Mcu, Standalone};

pub use crate::{Config, Param, Stop};
use crate::{Description, Error, Family};

/// The part that [`device`] is: the STM32U595 in an LQFP144 with the SMPS, as
/// on the NUCLEO-U5A5ZJ-Q, which has the STM32U5A5.
pub const PART: &str = "STM32U595ZJTQ";

/// A part of the STM32U595, such as `"STM32U595VJT"`. A Q at the end is for the
/// SMPS.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::U5, &crate::u5::stm32u595()?, name)
}

/// The STM32U595 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
