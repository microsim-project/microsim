//! The ATtiny20, built from its description in `chips/attiny20`.

use std::sync::OnceLock;

use microsim_desc::Chip;

pub use super::chip::reduced::{Mcu, Standalone};
pub use super::chip::{Avr, Config, Image, Memory, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (2 KiB).
pub const FLASH_WORDS: usize = 0x0400;
/// First address of SRAM. Everything below is I/O registers.
pub const RAM_START: u16 = 0x0040;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x00BF;

const FAMILY: &str = include_str!("../chips/attiny20/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 10] = [
    ("ac", include_str!("../chips/attiny20/ac.toml")),
    ("adc_8_channels", include_str!("../chips/attiny20/adc_8_channels.toml")),
    ("cpu", include_str!("../chips/attiny20/cpu.toml")),
    ("exint", include_str!("../chips/attiny20/exint.toml")),
    ("port", include_str!("../chips/attiny20/port.toml")),
    ("spi", include_str!("../chips/attiny20/spi.toml")),
    ("tc16", include_str!("../chips/attiny20/tc16.toml")),
    ("tc8", include_str!("../chips/attiny20/tc8.toml")),
    ("twi_slave", include_str!("../chips/attiny20/twi_slave.toml")),
    ("wdt", include_str!("../chips/attiny20/wdt.toml")),
];

const ATTINY20: &str = include_str!("../chips/attiny20/attiny20.toml");

/// The ATtiny20's description.
pub fn description() -> Result<Chip, microsim_desc::Error> {
    microsim_desc::load(FAMILY, &KINDS, ATTINY20)
}

/// The part that [`device`] is: the ATtiny20 in a 14-lead SOIC.
pub const PART: &str = "ATtiny20-SSU";

/// A part of the ATtiny20, such as `"ATtiny20-XU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&description()?, name)
}

/// The ATtiny20 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
