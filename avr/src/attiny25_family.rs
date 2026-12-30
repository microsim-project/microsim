//! The descriptions of the ATtiny25/45/85 family that come with the crate:
//! all three from doc2586Q, in the files of `chips/attiny25`. They have the
//! same peripherals, and differ in the sizes of their memories.

use microsim_desc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/attiny25/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 11] = [
    ("ac", include_str!("../chips/attiny25/ac.toml")),
    ("adc_polarity", include_str!("../chips/attiny25/adc_polarity.toml")),
    ("cpu", include_str!("../chips/attiny25/cpu.toml")),
    ("eeprom", include_str!("../chips/attiny25/eeprom.toml")),
    ("exint", include_str!("../chips/attiny25/exint.toml")),
    ("fast_pll", include_str!("../chips/attiny25/fast_pll.toml")),
    ("port", include_str!("../chips/attiny25/port.toml")),
    ("tc8", include_str!("../chips/attiny25/tc8.toml")),
    ("tc8_fast", include_str!("../chips/attiny25/tc8_fast.toml")),
    ("usi", include_str!("../chips/attiny25/usi.toml")),
    ("wdt", include_str!("../chips/attiny25/wdt.toml")),
];

/// The chip file of the ATtiny25.
pub const ATTINY25: &str = include_str!("../chips/attiny25/attiny25.toml");
/// The chip file of the ATtiny45.
pub const ATTINY45: &str = include_str!("../chips/attiny25/attiny45.toml");
/// The chip file of the ATtiny85.
pub const ATTINY85: &str = include_str!("../chips/attiny25/attiny85.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATTINY85`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, &KINDS, text)
}

/// The ATtiny25's description.
pub fn attiny25() -> Result<Chip, Error> {
    chip(ATTINY25)
}

/// The ATtiny45's description.
pub fn attiny45() -> Result<Chip, Error> {
    chip(ATTINY45)
}

/// The ATtiny85's description.
pub fn attiny85() -> Result<Chip, Error> {
    chip(ATTINY85)
}

#[cfg(test)]
mod tests;
