//! The ATtiny4313, built from its description in `chips/attiny2313a`.

use std::sync::OnceLock;

pub use super::chip::{Avr, Config, Image, Mcu, Memory, Standalone, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (4 KiB).
pub const FLASH_WORDS: usize = 0x0800;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0060;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x015F;

/// The part that [`device`] is: the ATtiny4313 in a 20-lead PDIP.
pub const PART: &str = "ATtiny4313-PU";

/// A part of the ATtiny4313, such as `"ATtiny4313-SU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::attiny2313a_family::attiny4313()?, name)
}

/// The ATtiny4313 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
