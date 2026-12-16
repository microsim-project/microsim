//! The ATmega32U4, built from its description in `chips/atmega16u4`.

use std::sync::OnceLock;

use super::device::{Device, Error};

pub use super::mega::{Config, Image, Mcu, Mega, Memory, Standalone, StartUp, Stop};

/// Flash size in 16-bit words (32 KiB).
pub const FLASH_WORDS: usize = 0x4000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0100;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x0AFF;

/// The part that [`device`] is: the ATmega32U4 in a 44-lead TQFP, with a
/// crystal as its clock.
pub const PART: &str = "ATmega32U4-AU";

/// A part of the ATmega32U4, such as `"ATmega32U4RC-MU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::atmega16u4::atmega32u4()?, name)
}

/// The ATmega32U4 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
