//! The ATtiny828, built from its description in `chips/attiny828`.

use std::sync::OnceLock;

pub use super::chip::{Avr, Config, Image, Mcu, Memory, Standalone, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (8 KiB).
pub const FLASH_WORDS: usize = 0x1000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0100;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x02FF;

/// The part that [`device`] is: the ATtiny828 in a 32-lead TQFP.
pub const PART: &str = "ATtiny828-AU";

const FAMILY: &str = include_str!("../chips/attiny828/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 13] = [
    ("ac", include_str!("../chips/attiny828/ac.toml")),
    ("adc_28_channels", include_str!("../chips/attiny828/adc_28_channels.toml")),
    ("cpu", include_str!("../chips/attiny828/cpu.toml")),
    ("eeprom", include_str!("../chips/attiny828/eeprom.toml")),
    ("exint", include_str!("../chips/attiny828/exint.toml")),
    ("port", include_str!("../chips/attiny828/port.toml")),
    ("spi", include_str!("../chips/attiny828/spi.toml")),
    ("tc16", include_str!("../chips/attiny828/tc16.toml")),
    ("tc8", include_str!("../chips/attiny828/tc8.toml")),
    ("tocpm", include_str!("../chips/attiny828/tocpm.toml")),
    ("twi_slave", include_str!("../chips/attiny828/twi_slave.toml")),
    ("usart", include_str!("../chips/attiny828/usart.toml")),
    ("wdt", include_str!("../chips/attiny828/wdt.toml")),
];

/// The ATtiny828's description.
pub(crate) fn description() -> Result<microsim_desc::Chip, microsim_desc::Error> {
    microsim_desc::load(FAMILY, &KINDS, include_str!("../chips/attiny828/attiny828.toml"))
}

/// A part of the ATtiny828, such as `"ATtiny828R-MU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&description()?, name)
}

/// The ATtiny828 as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
