//! The ATmega16U2, built from its description in `chips/atmega8u2`.

use std::sync::OnceLock;

use super::device::{Device, Error};

pub use super::mega::{Config, Image, Mcu, Mega, Memory, Standalone, StartUp, Stop};

/// Flash size in 16-bit words (16 KiB).
pub const FLASH_WORDS: usize = 0x2000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0100;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x02FF;

/// The part that [`device`] is: the ATmega16U2 in a 32-lead TQFP, with a
/// crystal as its clock.
pub const PART: &str = "ATmega16U2-AU";

/// A part of the ATmega16U2, such as `"ATmega16U2-MU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::atmega8u2::atmega16u2()?, name)
}

/// The ATmega16U2 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
