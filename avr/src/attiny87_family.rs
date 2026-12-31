//! The descriptions of the ATtiny87/167 family that come with the crate:
//! both from DS40002167A, in the files of `chips/attiny87`. They have the
//! same peripherals, and differ in the sizes of their memories.

use microsim_desc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/attiny87/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 12] = [
    ("ac", include_str!("../chips/attiny87/ac.toml")),
    ("adc_xref", include_str!("../chips/attiny87/adc_xref.toml")),
    ("cpu", include_str!("../chips/attiny87/cpu.toml")),
    ("eeprom", include_str!("../chips/attiny87/eeprom.toml")),
    ("exint", include_str!("../chips/attiny87/exint.toml")),
    ("lin", include_str!("../chips/attiny87/lin.toml")),
    ("port", include_str!("../chips/attiny87/port.toml")),
    ("spi", include_str!("../chips/attiny87/spi.toml")),
    ("tc16_8_outputs", include_str!("../chips/attiny87/tc16_8_outputs.toml")),
    ("tc8_async_one_unit", include_str!("../chips/attiny87/tc8_async_one_unit.toml")),
    ("usi", include_str!("../chips/attiny87/usi.toml")),
    ("wdt", include_str!("../chips/attiny87/wdt.toml")),
];

/// The chip file of the ATtiny87.
pub const ATTINY87: &str = include_str!("../chips/attiny87/attiny87.toml");
/// The chip file of the ATtiny167.
pub const ATTINY167: &str = include_str!("../chips/attiny87/attiny167.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATTINY167`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, &KINDS, text)
}

/// The ATtiny87's description.
pub fn attiny87() -> Result<Chip, Error> {
    chip(ATTINY87)
}

/// The ATtiny167's description.
pub fn attiny167() -> Result<Chip, Error> {
    chip(ATTINY167)
}

#[cfg(test)]
mod tests;
