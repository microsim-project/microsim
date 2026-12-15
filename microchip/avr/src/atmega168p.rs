//! The ATmega168P, built from its description in `chips/atmega48`. It has
//! the ATmega328P's peripherals, with half the flash, SRAM and EEPROM.

use std::sync::OnceLock;

use super::device::{Device, Error};

pub use super::mega::{Config, Image, Mcu, Mega, Memory, Standalone, StartUp, Stop};

/// The part that [`device`] is: the ATmega168P in a 32-lead TQFP, whose
/// pins carry every pad.
pub const PART: &str = "ATmega168P-20AU";

/// A part of the ATmega168P, such as `"ATmega168PV-10PU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::atmega48::atmega168p()?, name)
}

/// The ATmega168P as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}
