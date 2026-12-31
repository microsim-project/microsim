//! The descriptions of the ATtiny48/88 family that come with the crate:
//! both from doc8008H, in the files of `chips/attiny48`. They have the
//! same peripherals, and differ in the sizes of their memories.

use microsim_desc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/attiny48/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 11] = [
    ("ac", include_str!("../chips/attiny48/ac.toml")),
    ("adc_internal", include_str!("../chips/attiny48/adc_internal.toml")),
    ("cpu", include_str!("../chips/attiny48/cpu.toml")),
    ("eeprom", include_str!("../chips/attiny48/eeprom.toml")),
    ("exint", include_str!("../chips/attiny48/exint.toml")),
    ("port", include_str!("../chips/attiny48/port.toml")),
    ("spi", include_str!("../chips/attiny48/spi.toml")),
    ("tc16", include_str!("../chips/attiny48/tc16.toml")),
    ("tc8_compare", include_str!("../chips/attiny48/tc8_compare.toml")),
    ("twi", include_str!("../chips/attiny48/twi.toml")),
    ("wdt", include_str!("../chips/attiny48/wdt.toml")),
];

/// The chip file of the ATtiny48.
pub const ATTINY48: &str = include_str!("../chips/attiny48/attiny48.toml");
/// The chip file of the ATtiny88.
pub const ATTINY88: &str = include_str!("../chips/attiny48/attiny88.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATTINY88`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, &KINDS, text)
}

/// The ATtiny48's description.
pub fn attiny48() -> Result<Chip, Error> {
    chip(ATTINY48)
}

/// The ATtiny88's description.
pub fn attiny88() -> Result<Chip, Error> {
    chip(ATTINY88)
}

#[cfg(test)]
mod tests;
