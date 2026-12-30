//! The ATtiny85, built from its description in `chips/attiny25`.

use std::sync::OnceLock;

pub use super::chip::{Avr, Config, Image, Mcu, Memory, Standalone, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (8 KiB).
pub const FLASH_WORDS: usize = 0x1000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0060;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x025F;

/// The part that [`device`] is: the ATtiny85 of up to 20 MHz in an 8-lead PDIP.
pub const PART: &str = "ATtiny85-20PU";

/// A part of the ATtiny85, such as `"ATtiny85V-10SU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::attiny25_family::attiny85()?, name)
}

/// The ATtiny85 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
