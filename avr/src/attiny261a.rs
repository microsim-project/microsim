//! The ATtiny261A, built from its description in `chips/attiny261a`.

use std::sync::OnceLock;

pub use super::chip::{Avr, Config, Image, Mcu, Memory, Standalone, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (2 KiB).
pub const FLASH_WORDS: usize = 0x0400;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0060;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x00DF;

/// The part that [`device`] is: the ATtiny261A in a 20-lead PDIP.
pub const PART: &str = "ATtiny261A-PU";

/// A part of the ATtiny261A, such as `"ATtiny261A-SU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::attiny261a_family::attiny261a()?, name)
}

/// The ATtiny261A as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}
