//! The ATtiny167, built from its description in `chips/attiny87`.

use std::sync::OnceLock;

pub use super::chip::{Avr, Config, Image, Mcu, Memory, Standalone, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (16 KiB).
pub const FLASH_WORDS: usize = 0x2000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0100;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x02FF;

/// The part that [`device`] is: the ATtiny167 in a 20-lead SOIC.
pub const PART: &str = "ATtiny167-SU";

/// A part of the ATtiny167, such as `"ATtiny167-XU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::attiny87_family::attiny167()?, name)
}

/// The ATtiny167 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
