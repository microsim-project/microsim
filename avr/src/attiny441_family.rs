//! The descriptions of the ATtiny441/841 family that come with the crate: both
//! from doc8495H, in the files of `chips/attiny441`. They have the same
//! peripherals, and differ in the sizes of their memories.

use microsim_desc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/attiny441/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 13] = [
    ("ac", include_str!("../chips/attiny441/ac.toml")),
    ("adc_two_comparators", include_str!("../chips/attiny441/adc_two_comparators.toml")),
    ("cpu", include_str!("../chips/attiny441/cpu.toml")),
    ("eeprom", include_str!("../chips/attiny441/eeprom.toml")),
    ("exint", include_str!("../chips/attiny441/exint.toml")),
    ("port", include_str!("../chips/attiny441/port.toml")),
    ("spi", include_str!("../chips/attiny441/spi.toml")),
    ("tc16", include_str!("../chips/attiny441/tc16.toml")),
    ("tc8", include_str!("../chips/attiny441/tc8.toml")),
    ("tocpm", include_str!("../chips/attiny441/tocpm.toml")),
    ("twi_slave", include_str!("../chips/attiny441/twi_slave.toml")),
    ("usart", include_str!("../chips/attiny441/usart.toml")),
    ("wdt", include_str!("../chips/attiny441/wdt.toml")),
];

/// The chip file of the ATtiny441.
pub const ATTINY441: &str = include_str!("../chips/attiny441/attiny441.toml");
/// The chip file of the ATtiny841.
pub const ATTINY841: &str = include_str!("../chips/attiny441/attiny841.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATTINY841`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, &KINDS, text)
}

/// The ATtiny441's description.
pub fn attiny441() -> Result<Chip, Error> {
    chip(ATTINY441)
}

/// The ATtiny841's description.
pub fn attiny841() -> Result<Chip, Error> {
    chip(ATTINY841)
}

#[cfg(test)]
mod tests;
