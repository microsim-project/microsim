//! The ATtiny1634, built from its description in `chips/attiny1634`.

use std::sync::OnceLock;

pub use super::chip::{Avr, Config, Image, Mcu, Memory, Standalone, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (16 KiB).
pub const FLASH_WORDS: usize = 0x2000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0100;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x04FF;

/// The part that [`device`] is: the ATtiny1634 in a 20-lead SOIC.
pub const PART: &str = "ATtiny1634-SU";

const FAMILY: &str = include_str!("../chips/attiny1634/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 12] = [
    ("ac", include_str!("../chips/attiny1634/ac.toml")),
    ("adc_12_channels", include_str!("../chips/attiny1634/adc_12_channels.toml")),
    ("cpu", include_str!("../chips/attiny1634/cpu.toml")),
    ("eeprom", include_str!("../chips/attiny1634/eeprom.toml")),
    ("exint", include_str!("../chips/attiny1634/exint.toml")),
    ("port", include_str!("../chips/attiny1634/port.toml")),
    ("tc16", include_str!("../chips/attiny1634/tc16.toml")),
    ("tc8", include_str!("../chips/attiny1634/tc8.toml")),
    ("twi_slave", include_str!("../chips/attiny1634/twi_slave.toml")),
    ("usart", include_str!("../chips/attiny1634/usart.toml")),
    ("usi", include_str!("../chips/attiny1634/usi.toml")),
    ("wdt", include_str!("../chips/attiny1634/wdt.toml")),
];

/// The ATtiny1634's description.
pub(crate) fn description() -> Result<microsim_desc::Chip, microsim_desc::Error> {
    microsim_desc::load(FAMILY, &KINDS, include_str!("../chips/attiny1634/attiny1634.toml"))
}

/// A part of the ATtiny1634, such as `"ATtiny1634R-MU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&description()?, name)
}

/// The ATtiny1634 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
