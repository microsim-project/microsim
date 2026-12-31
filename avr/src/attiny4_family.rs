//! The descriptions of the ATtiny4, 5, 9 and 10 that come with the crate: all
//! four from DS40002060A, in the files of `chips/attiny4`. They differ in the
//! size of their flash, and the ATtiny4 and 9 have no ADC.

use microsim_desc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/attiny4/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 8] = [
    ("ac_pins", include_str!("../chips/attiny4/ac_pins.toml")),
    ("adc_8_bits", include_str!("../chips/attiny4/adc_8_bits.toml")),
    ("cpu", include_str!("../chips/attiny4/cpu.toml")),
    ("exint", include_str!("../chips/attiny4/exint.toml")),
    ("port", include_str!("../chips/attiny4/port.toml")),
    ("tc16", include_str!("../chips/attiny4/tc16.toml")),
    ("vlm", include_str!("../chips/attiny4/vlm.toml")),
    ("wdt", include_str!("../chips/attiny4/wdt.toml")),
];

/// The chip file of the ATtiny4.
pub const ATTINY4: &str = include_str!("../chips/attiny4/attiny4.toml");
/// The chip file of the ATtiny5.
pub const ATTINY5: &str = include_str!("../chips/attiny4/attiny5.toml");
/// The chip file of the ATtiny9.
pub const ATTINY9: &str = include_str!("../chips/attiny4/attiny9.toml");
/// The chip file of the ATtiny10.
pub const ATTINY10: &str = include_str!("../chips/attiny4/attiny10.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATTINY10`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, &KINDS, text)
}

/// The ATtiny4's description.
pub fn attiny4() -> Result<Chip, Error> {
    chip(ATTINY4)
}

/// The ATtiny5's description.
pub fn attiny5() -> Result<Chip, Error> {
    chip(ATTINY5)
}

/// The ATtiny9's description.
pub fn attiny9() -> Result<Chip, Error> {
    chip(ATTINY9)
}

/// The ATtiny10's description.
pub fn attiny10() -> Result<Chip, Error> {
    chip(ATTINY10)
}
