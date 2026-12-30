//! The descriptions of the ATtiny24A/44A/84A family that come with the crate:
//! all three from DS40002269A, in the files of `chips/attiny24a`. They have the
//! same peripherals, and differ in the sizes of their memories.

use microsim_desc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/attiny24a/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 10] = [
    ("ac", include_str!("../chips/attiny24a/ac.toml")),
    ("adc_bipolar", include_str!("../chips/attiny24a/adc_bipolar.toml")),
    ("cpu", include_str!("../chips/attiny24a/cpu.toml")),
    ("eeprom", include_str!("../chips/attiny24a/eeprom.toml")),
    ("exint", include_str!("../chips/attiny24a/exint.toml")),
    ("port", include_str!("../chips/attiny24a/port.toml")),
    ("tc16", include_str!("../chips/attiny24a/tc16.toml")),
    ("tc8", include_str!("../chips/attiny24a/tc8.toml")),
    ("usi", include_str!("../chips/attiny24a/usi.toml")),
    ("wdt", include_str!("../chips/attiny24a/wdt.toml")),
];

/// The chip file of the ATtiny24A.
pub const ATTINY24A: &str = include_str!("../chips/attiny24a/attiny24a.toml");
/// The chip file of the ATtiny44A.
pub const ATTINY44A: &str = include_str!("../chips/attiny24a/attiny44a.toml");
/// The chip file of the ATtiny84A.
pub const ATTINY84A: &str = include_str!("../chips/attiny24a/attiny84a.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATTINY84A`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, &KINDS, text)
}

/// The ATtiny24A's description.
pub fn attiny24a() -> Result<Chip, Error> {
    chip(ATTINY24A)
}

/// The ATtiny44A's description.
pub fn attiny44a() -> Result<Chip, Error> {
    chip(ATTINY44A)
}

/// The ATtiny84A's description.
pub fn attiny84a() -> Result<Chip, Error> {
    chip(ATTINY84A)
}

#[cfg(test)]
mod tests;
