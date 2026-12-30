//! The descriptions of the ATtiny2313A and ATtiny4313 that come with the crate:
//! both from doc8246B, in the files of `chips/attiny2313a`. They have the same
//! peripherals, and differ in the sizes of their memories.

use microsim_desc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/attiny2313a/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 10] = [
    ("ac", include_str!("../chips/attiny2313a/ac.toml")),
    ("cpu", include_str!("../chips/attiny2313a/cpu.toml")),
    ("eeprom", include_str!("../chips/attiny2313a/eeprom.toml")),
    ("exint", include_str!("../chips/attiny2313a/exint.toml")),
    ("port", include_str!("../chips/attiny2313a/port.toml")),
    ("tc16", include_str!("../chips/attiny2313a/tc16.toml")),
    ("tc8", include_str!("../chips/attiny2313a/tc8.toml")),
    ("usart", include_str!("../chips/attiny2313a/usart.toml")),
    ("usi", include_str!("../chips/attiny2313a/usi.toml")),
    ("wdt", include_str!("../chips/attiny2313a/wdt.toml")),
];

/// The chip file of the ATtiny2313A.
pub const ATTINY2313A: &str = include_str!("../chips/attiny2313a/attiny2313a.toml");
/// The chip file of the ATtiny4313.
pub const ATTINY4313: &str = include_str!("../chips/attiny2313a/attiny4313.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATTINY4313`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, &KINDS, text)
}

/// The ATtiny2313A's description.
pub fn attiny2313a() -> Result<Chip, Error> {
    chip(ATTINY2313A)
}

/// The ATtiny4313's description.
pub fn attiny4313() -> Result<Chip, Error> {
    chip(ATTINY4313)
}

#[cfg(test)]
mod tests;
