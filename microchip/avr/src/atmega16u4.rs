//! The descriptions of the ATmega16U4/32U4 family that come with the crate:
//! the ATmega32U4 from Atmel-7766J, in the files of `chips/atmega16u4`.

use microsim_chipdesc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/atmega16u4/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 16] = [
    ("ac", include_str!("../chips/atmega16u4/ac.toml")),
    ("adc", include_str!("../chips/atmega16u4/adc.toml")),
    ("cpu", include_str!("../chips/atmega16u4/cpu.toml")),
    ("eeprom", include_str!("../chips/atmega16u4/eeprom.toml")),
    ("exint", include_str!("../chips/atmega16u4/exint.toml")),
    ("jtag", include_str!("../chips/atmega16u4/jtag.toml")),
    ("pll", include_str!("../chips/atmega16u4/pll.toml")),
    ("port", include_str!("../chips/atmega16u4/port.toml")),
    ("spi", include_str!("../chips/atmega16u4/spi.toml")),
    ("tc10", include_str!("../chips/atmega16u4/tc10.toml")),
    ("tc16", include_str!("../chips/atmega16u4/tc16.toml")),
    ("tc8", include_str!("../chips/atmega16u4/tc8.toml")),
    ("twi", include_str!("../chips/atmega16u4/twi.toml")),
    ("usart", include_str!("../chips/atmega16u4/usart.toml")),
    ("usb_device", include_str!("../chips/atmega16u4/usb_device.toml")),
    ("wdt", include_str!("../chips/atmega16u4/wdt.toml")),
];

/// The chip file of the ATmega32U4.
pub const ATMEGA32U4: &str = include_str!("../chips/atmega16u4/atmega32u4.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATMEGA32U4`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_chipdesc::load(FAMILY, &KINDS, text)
}

/// The ATmega32U4's description.
pub fn atmega32u4() -> Result<Chip, Error> {
    chip(ATMEGA32U4)
}
