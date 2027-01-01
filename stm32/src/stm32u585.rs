//! The STM32U585, built from its description in `chips/u5`.
//!
//! It is a larger [STM32U545](crate::stm32u545), whose module says more of the
//! peripherals, the low-power modes, the core and TrustZone. It has 2 MiB of
//! flash and SRAM3, and besides the STM32U545's peripherals USART2, COMP2,
//! OPAMP2, SAI2, SDMMC2, OCTOSPI2 with OTFDEC2, the
//! [OCTOSPIM](crate::octospim), the [DMA2D](crate::dma2d), the
//! [FSMC](crate::fsmc), and four more filters in MDF1, which all have models. In
//! place of the USB it has the [OTG_FS](crate::otg_fs), as a device and a host.
//!
//! UCPD1 and the TSC have none, and stop the run when touched, naming the
//! register.
//!
//! The errata sheet ES0499 rev 12 has more for revision X than for W and U, and
//! [`Config::revision`] selects one. Without a model are what depends on the
//! temperature or the supplies (sections 2.2.6, 2.2.9 and 2.2.12), the currents
//! (2.4.1), noise on a receive line (2.21.1), the overcapture of section
//! 2.17.4, the DCACHE after Stop modes (2.2.11) and the bootloader (2.2.17 and
//! 2.2.18).

use std::sync::OnceLock;

pub use microsim_arm::v8m::{Mcu, Standalone};

pub use crate::{Config, Param, Stop};
use crate::{Description, Error, Family};

/// The part that [`device`] is: the STM32U585 in a UFBGA169 with the SMPS, as
/// on the B-U585I-IOT02A.
pub const PART: &str = "STM32U585AIIQ";

/// A part of the STM32U585, such as `"STM32U585CIU"`. A Q at the end is for the
/// SMPS.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::U5, &crate::u5::stm32u585()?, name)
}

/// The STM32U585 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
