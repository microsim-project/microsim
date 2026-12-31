//! The descriptions of the ATtiny261A/461A/861A family that come with the
//! crate: all three from doc8197C, in the files of `chips/attiny261a`. They
//! have the same peripherals, and differ in the sizes of their memories.

use microsim_desc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/attiny261a/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 11] = [
    ("ac", include_str!("../chips/attiny261a/ac.toml")),
    ("adc_gain", include_str!("../chips/attiny261a/adc_gain.toml")),
    ("cpu", include_str!("../chips/attiny261a/cpu.toml")),
    ("eeprom", include_str!("../chips/attiny261a/eeprom.toml")),
    ("exint", include_str!("../chips/attiny261a/exint.toml")),
    ("fast_pll", include_str!("../chips/attiny261a/fast_pll.toml")),
    ("port", include_str!("../chips/attiny261a/port.toml")),
    ("tc10_protected", include_str!("../chips/attiny261a/tc10_protected.toml")),
    ("tc8_16", include_str!("../chips/attiny261a/tc8_16.toml")),
    ("usi", include_str!("../chips/attiny261a/usi.toml")),
    ("wdt", include_str!("../chips/attiny261a/wdt.toml")),
];

/// The chip file of the ATtiny261A.
pub const ATTINY261A: &str = include_str!("../chips/attiny261a/attiny261a.toml");
/// The chip file of the ATtiny461A.
pub const ATTINY461A: &str = include_str!("../chips/attiny261a/attiny461a.toml");
/// The chip file of the ATtiny861A.
pub const ATTINY861A: &str = include_str!("../chips/attiny261a/attiny861a.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATTINY861A`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, &KINDS, text)
}

/// The ATtiny261A's description.
pub fn attiny261a() -> Result<Chip, Error> {
    chip(ATTINY261A)
}

/// The ATtiny461A's description.
pub fn attiny461a() -> Result<Chip, Error> {
    chip(ATTINY461A)
}

/// The ATtiny861A's description.
pub fn attiny861a() -> Result<Chip, Error> {
    chip(ATTINY861A)
}

#[cfg(test)]
mod tests;
