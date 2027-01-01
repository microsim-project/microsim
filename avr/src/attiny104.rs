//! The ATtiny104, built from its description in `chips/attiny102`.

use std::sync::OnceLock;

pub use super::chip::reduced::{Mcu, Standalone};
pub use super::chip::{Avr, Config, Image, Memory, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (1 KiB).
pub const FLASH_WORDS: usize = 0x0200;
/// First address of SRAM. Everything below is I/O registers.
pub const RAM_START: u16 = 0x0040;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x005F;

/// The part that [`device`] is: the ATtiny104 in a 14-lead SOIC.
pub const PART: &str = "ATtiny104-SSNR";

/// A part of the ATtiny104, such as `"ATtiny104F-SSNR"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::attiny102_family::attiny104()?, name)
}

/// The ATtiny104 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
