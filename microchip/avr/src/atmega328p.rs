//! The ATmega328P, built from its description in `chips/atmega48`.

use std::sync::OnceLock;

use super::device::{Device, Error};

pub use super::mega::{Config, Image, Mcu, Mega, Memory, Standalone, StartUp, Stop};

/// Flash size in 16-bit words (32 KiB).
pub const FLASH_WORDS: usize = 0x4000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0100;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x08FF;

/// The part that [`device`] is: the ATmega328P in a 32-lead TQFP, whose
/// pins carry every pad.
pub const PART: &str = "ATmega328P-AU";

/// A part of the ATmega328P, such as `"ATmega328P-PU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::atmega48::atmega328p()?, name)
}

/// The ATmega328P as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}
