//! The ATtiny43U, built from its description in `chips/attiny43u`.

use std::sync::OnceLock;

pub use super::chip::{Avr, Config, Image, Mcu, Memory, Standalone, Stop};
use super::device::{Device, Error};

/// Flash size in 16-bit words (4 KiB).
pub const FLASH_WORDS: usize = 0x0800;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0060;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x015F;

/// The part that [`device`] is: the ATtiny43U in a 20-lead SOIC.
pub const PART: &str = "ATtiny43U-SU";

const FAMILY: &str = include_str!("../chips/attiny43u/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 9] = [
    ("ac", include_str!("../chips/attiny43u/ac.toml")),
    ("adc_battery", include_str!("../chips/attiny43u/adc_battery.toml")),
    ("cpu", include_str!("../chips/attiny43u/cpu.toml")),
    ("eeprom", include_str!("../chips/attiny43u/eeprom.toml")),
    ("exint", include_str!("../chips/attiny43u/exint.toml")),
    ("port", include_str!("../chips/attiny43u/port.toml")),
    ("tc8", include_str!("../chips/attiny43u/tc8.toml")),
    ("usi", include_str!("../chips/attiny43u/usi.toml")),
    ("wdt", include_str!("../chips/attiny43u/wdt.toml")),
];

/// The ATtiny43U's description.
pub(crate) fn description() -> Result<microsim_desc::Chip, microsim_desc::Error> {
    microsim_desc::load(FAMILY, &KINDS, include_str!("../chips/attiny43u/attiny43u.toml"))
}

/// A part of the ATtiny43U, such as `"ATtiny43U-MU"`.
pub fn part(name: &str) -> Result<Device, Error> {
    Device::new(&description()?, name)
}

/// The ATtiny43U as [`PART`].
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
