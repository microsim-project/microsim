//! The ATtiny2313A, built from its description in `chips/attiny2313a`.

use std::sync::OnceLock;

pub use super::chip::{Avr, Config, Image, Mcu, Memory, Standalone, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (2 KiB).
pub const FLASH_WORDS: usize = 0x0400;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0060;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x00DF;

/// The part that [`device`] is: the ATtiny2313A in a 20-lead PDIP.
pub const PART: &str = "ATtiny2313A-PU";

/// A part of the ATtiny2313A, such as `"ATtiny2313A-SU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::attiny2313a_family::attiny2313a()?, name)
}

/// The ATtiny2313A as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}
