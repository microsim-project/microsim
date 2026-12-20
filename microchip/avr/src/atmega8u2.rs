//! The descriptions of the ATmega8U2/16U2/32U2 family that come with the
//! crate: the ATmega16U2 from Atmel-7799E, in the files of `chips/atmega8u2`.

use microsim_chipdesc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/atmega8u2/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 12] = [
    ("ac", include_str!("../chips/atmega8u2/ac.toml")),
    ("cpu", include_str!("../chips/atmega8u2/cpu.toml")),
    ("eeprom", include_str!("../chips/atmega8u2/eeprom.toml")),
    ("exint", include_str!("../chips/atmega8u2/exint.toml")),
    ("port", include_str!("../chips/atmega8u2/port.toml")),
    ("spi", include_str!("../chips/atmega8u2/spi.toml")),
    ("tc16", include_str!("../chips/atmega8u2/tc16.toml")),
    ("tc8", include_str!("../chips/atmega8u2/tc8.toml")),
    ("usart", include_str!("../chips/atmega8u2/usart.toml")),
    ("usb_controller", include_str!("../chips/atmega8u2/usb_controller.toml")),
    ("usb_pll", include_str!("../chips/atmega8u2/usb_pll.toml")),
    ("wdt", include_str!("../chips/atmega8u2/wdt.toml")),
];

/// The chip file of the ATmega16U2.
pub const ATMEGA16U2: &str = include_str!("../chips/atmega8u2/atmega16u2.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATMEGA16U2`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_chipdesc::load(FAMILY, &KINDS, text)
}

/// The ATmega16U2's description.
pub fn atmega16u2() -> Result<Chip, Error> {
    chip(ATMEGA16U2)
}
