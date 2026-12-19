//! The descriptions of the ATmega48A/PA/88A/PA/168A/PA/328/P family that come
//! with the crate: the ATmega328P from DS40002061B and the ATmega168P from
//! DS40002065A, in the files of `chips/atmega48`.

use microsim_chipdesc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/atmega48/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 13] = [
    ("ac", include_str!("../chips/atmega48/ac.toml")),
    ("adc", include_str!("../chips/atmega48/adc.toml")),
    ("cpu", include_str!("../chips/atmega48/cpu.toml")),
    ("eeprom", include_str!("../chips/atmega48/eeprom.toml")),
    ("exint", include_str!("../chips/atmega48/exint.toml")),
    ("port", include_str!("../chips/atmega48/port.toml")),
    ("spi", include_str!("../chips/atmega48/spi.toml")),
    ("tc16", include_str!("../chips/atmega48/tc16.toml")),
    ("tc8", include_str!("../chips/atmega48/tc8.toml")),
    ("tc8_async", include_str!("../chips/atmega48/tc8_async.toml")),
    ("twi", include_str!("../chips/atmega48/twi.toml")),
    ("usart", include_str!("../chips/atmega48/usart.toml")),
    ("wdt", include_str!("../chips/atmega48/wdt.toml")),
];

/// The chip file of the ATmega328P.
pub const ATMEGA328P: &str = include_str!("../chips/atmega48/atmega328p.toml");

/// The chip file of the ATmega168P.
pub const ATMEGA168P: &str = include_str!("../chips/atmega48/atmega168p.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATMEGA328P`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_chipdesc::load(FAMILY, &KINDS, text)
}

/// A chip of the family from the text of its chip file, with the kind file
/// `kind` replaced by `kind_text`, for tests that need a register the family
/// lacks.
#[cfg(test)]
pub fn chip_with_kind(kind: &str, kind_text: &str, text: &str) -> Result<Chip, Error> {
    let mut kinds: Vec<(&str, &str)> = KINDS.to_vec();
    let file = kinds.iter_mut().find(|(name, _)| *name == kind).expect("a kind of the family");
    file.1 = kind_text;
    microsim_chipdesc::load(FAMILY, &kinds, text)
}

/// The ATmega328P's description.
pub fn atmega328p() -> Result<Chip, Error> {
    chip(ATMEGA328P)
}

/// The ATmega168P's description.
pub fn atmega168p() -> Result<Chip, Error> {
    chip(ATMEGA168P)
}
