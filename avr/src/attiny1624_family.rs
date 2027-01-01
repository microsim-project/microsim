//! The descriptions of the tinyAVR 2-series chips that come with the crate, in
//! the files of `chips/attiny1624`.

use microsim_desc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/attiny1624/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 26] = [
    ("ac", include_str!("../chips/attiny1624/ac.toml")),
    ("adc", include_str!("../chips/attiny1624/adc.toml")),
    ("bod", include_str!("../chips/attiny1624/bod.toml")),
    ("ccl", include_str!("../chips/attiny1624/ccl.toml")),
    ("clkctrl", include_str!("../chips/attiny1624/clkctrl.toml")),
    ("cpu", include_str!("../chips/attiny1624/cpu.toml")),
    ("cpuint", include_str!("../chips/attiny1624/cpuint.toml")),
    ("crcscan", include_str!("../chips/attiny1624/crcscan.toml")),
    ("evsys", include_str!("../chips/attiny1624/evsys.toml")),
    ("gpio", include_str!("../chips/attiny1624/gpio.toml")),
    ("nvmctrl", include_str!("../chips/attiny1624/nvmctrl.toml")),
    ("port", include_str!("../chips/attiny1624/port.toml")),
    ("portmux", include_str!("../chips/attiny1624/portmux.toml")),
    ("rstctrl", include_str!("../chips/attiny1624/rstctrl.toml")),
    ("rtc", include_str!("../chips/attiny1624/rtc.toml")),
    ("sigrow", include_str!("../chips/attiny1624/sigrow.toml")),
    ("slpctrl", include_str!("../chips/attiny1624/slpctrl.toml")),
    ("spi", include_str!("../chips/attiny1624/spi.toml")),
    ("syscfg", include_str!("../chips/attiny1624/syscfg.toml")),
    ("tca", include_str!("../chips/attiny1624/tca.toml")),
    ("tcb", include_str!("../chips/attiny1624/tcb.toml")),
    ("twi", include_str!("../chips/attiny1624/twi.toml")),
    ("usart", include_str!("../chips/attiny1624/usart.toml")),
    ("vport", include_str!("../chips/attiny1624/vport.toml")),
    ("vref", include_str!("../chips/attiny1624/vref.toml")),
    ("wdt", include_str!("../chips/attiny1624/wdt.toml")),
];

/// The chip file of the ATtiny424.
pub const ATTINY424: &str = include_str!("../chips/attiny1624/attiny424.toml");

/// The chip file of the ATtiny426.
pub const ATTINY426: &str = include_str!("../chips/attiny1624/attiny426.toml");

/// The chip file of the ATtiny427.
pub const ATTINY427: &str = include_str!("../chips/attiny1624/attiny427.toml");

/// The chip file of the ATtiny824.
pub const ATTINY824: &str = include_str!("../chips/attiny1624/attiny824.toml");

/// The chip file of the ATtiny826.
pub const ATTINY826: &str = include_str!("../chips/attiny1624/attiny826.toml");

/// The chip file of the ATtiny827.
pub const ATTINY827: &str = include_str!("../chips/attiny1624/attiny827.toml");

/// The chip file of the ATtiny1624.
pub const ATTINY1624: &str = include_str!("../chips/attiny1624/attiny1624.toml");

/// The chip file of the ATtiny1626.
pub const ATTINY1626: &str = include_str!("../chips/attiny1624/attiny1626.toml");

/// The chip file of the ATtiny1627.
pub const ATTINY1627: &str = include_str!("../chips/attiny1624/attiny1627.toml");

/// The chip file of the ATtiny3224.
pub const ATTINY3224: &str = include_str!("../chips/attiny1624/attiny3224.toml");

/// The chip file of the ATtiny3226.
pub const ATTINY3226: &str = include_str!("../chips/attiny1624/attiny3226.toml");

/// The chip file of the ATtiny3227.
pub const ATTINY3227: &str = include_str!("../chips/attiny1624/attiny3227.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATTINY1624`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, &KINDS, text)
}

/// The ATtiny424's description.
pub fn attiny424() -> Result<Chip, Error> {
    chip(ATTINY424)
}

/// The ATtiny426's description.
pub fn attiny426() -> Result<Chip, Error> {
    chip(ATTINY426)
}

/// The ATtiny427's description.
pub fn attiny427() -> Result<Chip, Error> {
    chip(ATTINY427)
}

/// The ATtiny824's description.
pub fn attiny824() -> Result<Chip, Error> {
    chip(ATTINY824)
}

/// The ATtiny826's description.
pub fn attiny826() -> Result<Chip, Error> {
    chip(ATTINY826)
}

/// The ATtiny827's description.
pub fn attiny827() -> Result<Chip, Error> {
    chip(ATTINY827)
}

/// The ATtiny1624's description.
pub fn attiny1624() -> Result<Chip, Error> {
    chip(ATTINY1624)
}

/// The ATtiny1626's description.
pub fn attiny1626() -> Result<Chip, Error> {
    chip(ATTINY1626)
}

/// The ATtiny1627's description.
pub fn attiny1627() -> Result<Chip, Error> {
    chip(ATTINY1627)
}

/// The ATtiny3224's description.
pub fn attiny3224() -> Result<Chip, Error> {
    chip(ATTINY3224)
}

/// The ATtiny3226's description.
pub fn attiny3226() -> Result<Chip, Error> {
    chip(ATTINY3226)
}

/// The ATtiny3227's description.
pub fn attiny3227() -> Result<Chip, Error> {
    chip(ATTINY3227)
}
