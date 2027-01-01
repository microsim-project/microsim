//! The ATtiny102, built from its description in `chips/attiny102`.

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

/// The part that [`device`] is: the ATtiny102 in an 8-lead SOIC.
pub const PART: &str = "ATtiny102-SSNR";

/// A part of the ATtiny102, such as `"ATtiny102-M7R"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::attiny102_family::attiny102()?, name)
}

/// The ATtiny102 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}
