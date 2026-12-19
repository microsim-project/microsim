//! The descriptions of the ATmega640/1280/1281/2560/2561 family that come with
//! the crate: the ATmega2560 from DS40002211A, in the files of
//! `chips/atmega640`.

use microsim_chipdesc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/atmega640/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 15] = [
    ("ac", include_str!("../chips/atmega640/ac.toml")),
    ("adc", include_str!("../chips/atmega640/adc.toml")),
    ("cpu", include_str!("../chips/atmega640/cpu.toml")),
    ("eeprom", include_str!("../chips/atmega640/eeprom.toml")),
    ("exint", include_str!("../chips/atmega640/exint.toml")),
    ("jtag", include_str!("../chips/atmega640/jtag.toml")),
    ("port", include_str!("../chips/atmega640/port.toml")),
    ("spi", include_str!("../chips/atmega640/spi.toml")),
    ("tc16", include_str!("../chips/atmega640/tc16.toml")),
    ("tc8", include_str!("../chips/atmega640/tc8.toml")),
    ("tc8_async", include_str!("../chips/atmega640/tc8_async.toml")),
    ("twi", include_str!("../chips/atmega640/twi.toml")),
    ("usart", include_str!("../chips/atmega640/usart.toml")),
    ("wdt", include_str!("../chips/atmega640/wdt.toml")),
    ("xmem", include_str!("../chips/atmega640/xmem.toml")),
];

/// The chip file of the ATmega2560.
pub const ATMEGA2560: &str = include_str!("../chips/atmega640/atmega2560.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATMEGA2560`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_chipdesc::load(FAMILY, &KINDS, text)
}

/// The ATmega2560's description.
pub fn atmega2560() -> Result<Chip, Error> {
    chip(ATMEGA2560)
}
