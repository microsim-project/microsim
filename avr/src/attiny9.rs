//! The ATtiny9, built from its description in `chips/attiny4`.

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

/// The part that [`device`] is: the ATtiny9 in a 6-lead SOT23.
pub const PART: &str = "ATtiny9-TSHR";

/// A part of the ATtiny9, such as `"ATtiny9-MAHR"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::attiny4_family::attiny9()?, name)
}

/// The ATtiny9 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}
