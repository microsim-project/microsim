//! The ATtiny84A, built from its description in `chips/attiny24a`.

use std::sync::OnceLock;

pub use super::chip::{Avr, Config, Image, Mcu, Memory, Standalone, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (8 KiB).
pub const FLASH_WORDS: usize = 0x1000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0060;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x025F;

/// The part that [`device`] is: the ATtiny84A in a 14-lead PDIP.
pub const PART: &str = "ATtiny84A-PU";

/// A part of the ATtiny84A, such as `"ATtiny84A-SSU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&super::attiny24a_family::attiny84a()?, name)
}

/// The ATtiny84A as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
