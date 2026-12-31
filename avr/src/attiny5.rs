//! The ATtiny5, built from its description in `chips/attiny4`.

use std::sync::OnceLock;

pub use super::chip::reduced::{Mcu, Standalone};
pub use super::chip::{Avr, Config, Image, Memory, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (512 bytes).
pub const FLASH_WORDS: usize = 0x0100;
/// First address of SRAM. Everything below is I/O registers.
pub const RAM_START: u16 = 0x0040;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x005F;

/// The part that [`device`] is: the ATtiny5 in a 6-lead SOT23.
pub const PART: &str = "ATtiny5-TSHR";

/// A part of the ATtiny5, such as `"ATtiny5-MAHR"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::attiny4_family::attiny5()?, name)
}

/// The ATtiny5 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}
