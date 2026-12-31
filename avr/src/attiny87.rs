//! The ATtiny87, built from its description in `chips/attiny87`.

use std::sync::OnceLock;

pub use super::chip::{Avr, Config, Image, Mcu, Memory, Standalone, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (8 KiB).
pub const FLASH_WORDS: usize = 0x1000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0100;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x02FF;

/// The part that [`device`] is: the ATtiny87 in a 20-lead SOIC.
pub const PART: &str = "ATtiny87-SU";

/// A part of the ATtiny87, such as `"ATtiny87-XU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::attiny87_family::attiny87()?, name)
}

/// The ATtiny87 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}
