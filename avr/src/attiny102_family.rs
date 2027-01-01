//! The descriptions of the ATtiny102 and 104 that come with the crate: both
//! from doc42505D, in the files of `chips/attiny102`. They differ in their
//! packages and signatures.

use microsim_desc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/attiny102/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 9] = [
    ("ac", include_str!("../chips/attiny102/ac.toml")),
    ("adc_4_references", include_str!("../chips/attiny102/adc_4_references.toml")),
    ("cpu", include_str!("../chips/attiny102/cpu.toml")),
    ("exint", include_str!("../chips/attiny102/exint.toml")),
    ("port", include_str!("../chips/attiny102/port.toml")),
    ("tc16", include_str!("../chips/attiny102/tc16.toml")),
    ("usart", include_str!("../chips/attiny102/usart.toml")),
    ("vlm", include_str!("../chips/attiny102/vlm.toml")),
    ("wdt", include_str!("../chips/attiny102/wdt.toml")),
];

/// The chip file of the ATtiny102.
pub const ATTINY102: &str = include_str!("../chips/attiny102/attiny102.toml");
/// The chip file of the ATtiny104.
pub const ATTINY104: &str = include_str!("../chips/attiny102/attiny104.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATTINY104`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, &KINDS, text)
}

/// The ATtiny102's description.
pub fn attiny102() -> Result<Chip, Error> {
    chip(ATTINY102)
}

/// The ATtiny104's description.
pub fn attiny104() -> Result<Chip, Error> {
    chip(ATTINY104)
}
