//! The ATtiny25, built from its description in `chips/attiny25`.

use std::sync::OnceLock;

pub use super::chip::{Avr, Config, Image, Mcu, Memory, Standalone, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (2 KiB).
pub const FLASH_WORDS: usize = 0x0400;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0060;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x00DF;

/// The part that [`device`] is: the ATtiny25 of up to 20 MHz in an 8-lead PDIP.
pub const PART: &str = "ATtiny25-20PU";

/// A part of the ATtiny25, such as `"ATtiny25V-10SU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::attiny25_family::attiny25()?, name)
}

/// The ATtiny25 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}
