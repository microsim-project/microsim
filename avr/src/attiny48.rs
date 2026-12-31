//! The ATtiny48, built from its description in `chips/attiny48`.

use std::sync::OnceLock;

pub use super::chip::{Avr, Config, Image, Mcu, Memory, Standalone, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (4 KiB).
pub const FLASH_WORDS: usize = 0x0800;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0100;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x01FF;

/// The part that [`device`] is: the ATtiny48 in a 32-lead TQFP.
pub const PART: &str = "ATtiny48-AU";

/// A part of the ATtiny48, such as `"ATtiny48-PU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::attiny48_family::attiny48()?, name)
}

/// The ATtiny48 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}
