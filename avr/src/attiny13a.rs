//! The ATtiny13A, built from its description in `chips/attiny13a`.

use std::sync::OnceLock;

pub use super::chip::{Avr, Config, Image, Mcu, Memory, Standalone, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (1 KiB).
pub const FLASH_WORDS: usize = 0x0200;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0060;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x009F;

/// The part that [`device`] is: the ATtiny13A in an 8-lead PDIP.
pub const PART: &str = "ATtiny13A-PU";

const FAMILY: &str = include_str!("../chips/attiny13a/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 8] = [
    ("ac", include_str!("../chips/attiny13a/ac.toml")),
    ("adc_single_ended", include_str!("../chips/attiny13a/adc_single_ended.toml")),
    ("cpu", include_str!("../chips/attiny13a/cpu.toml")),
    ("eeprom", include_str!("../chips/attiny13a/eeprom.toml")),
    ("exint", include_str!("../chips/attiny13a/exint.toml")),
    ("port", include_str!("../chips/attiny13a/port.toml")),
    ("tc8", include_str!("../chips/attiny13a/tc8.toml")),
    ("wdt", include_str!("../chips/attiny13a/wdt.toml")),
];

/// The ATtiny13A's description.
pub(crate) fn description() -> Result<microsim_desc::Chip, microsim_desc::Error> {
    microsim_desc::load(FAMILY, &KINDS, include_str!("../chips/attiny13a/attiny13a.toml"))
}

/// A part of the ATtiny13A, such as `"ATtiny13A-SU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&description()?, name)
}

/// The ATtiny13A as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
