//! The ATtiny40, built from its description in `chips/attiny40`.

use std::sync::OnceLock;

use microsim_desc::Chip;

pub use super::chip::reduced::{Mcu, Standalone};
pub use super::chip::{Avr, Config, Image, Memory, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (4 KiB).
pub const FLASH_WORDS: usize = 0x0800;
/// First address of SRAM. Everything below is I/O registers.
pub const RAM_START: u16 = 0x0040;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x013F;

const FAMILY: &str = include_str!("../chips/attiny40/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 10] = [
    ("ac", include_str!("../chips/attiny40/ac.toml")),
    ("adc_12_channels", include_str!("../chips/attiny40/adc_12_channels.toml")),
    ("cpu", include_str!("../chips/attiny40/cpu.toml")),
    ("exint", include_str!("../chips/attiny40/exint.toml")),
    ("port", include_str!("../chips/attiny40/port.toml")),
    ("spi", include_str!("../chips/attiny40/spi.toml")),
    ("tc8", include_str!("../chips/attiny40/tc8.toml")),
    ("tc8_16", include_str!("../chips/attiny40/tc8_16.toml")),
    ("twi_slave", include_str!("../chips/attiny40/twi_slave.toml")),
    ("wdt", include_str!("../chips/attiny40/wdt.toml")),
];

const ATTINY40: &str = include_str!("../chips/attiny40/attiny40.toml");

/// The ATtiny40's description.
pub fn description() -> Result<Chip, microsim_desc::Error> {
    microsim_desc::load(FAMILY, &KINDS, ATTINY40)
}

/// The part that [`device`] is: the ATtiny40 in a 20-lead SOIC.
pub const PART: &str = "ATtiny40-SU";

/// A part of the ATtiny40, such as `"ATtiny40-MMH"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&description()?, name)
}

/// The ATtiny40 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
