//! The ATmega2560, built from its description in `chips/atmega640`.

use std::sync::OnceLock;

use super::device::{Device, Error};

pub use super::mega::{Config, Image, Mcu, Mega, Memory, Standalone, StartUp, Stop};

/// Flash size in 16-bit words (256 KiB).
pub const FLASH_WORDS: usize = 0x2_0000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0200;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x21FF;

/// The part that [`device`] is: the ATmega2560 in a 100-lead TQFP, for
/// 16 MHz.
pub const PART: &str = "ATmega2560-16AU";

/// A part of the ATmega2560, such as `"ATmega2560V-8AU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::atmega640::atmega2560()?, name)
}

/// The ATmega2560 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
