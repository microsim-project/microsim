//! The descriptions of the tinyAVR 0- and 1-series chips that come with the
//! crate, in the files of `chips/attiny1614`.

use microsim_desc::{Chip, Error};

const FAMILY: &str = include_str!("../chips/attiny1614/family.toml");

/// Each kind of peripheral, by name, and its file.
const KINDS: [(&str, &str); 28] = [
    ("ac", include_str!("../chips/attiny1614/ac.toml")),
    ("adc", include_str!("../chips/attiny1614/adc.toml")),
    ("bod", include_str!("../chips/attiny1614/bod.toml")),
    ("ccl", include_str!("../chips/attiny1614/ccl.toml")),
    ("clkctrl", include_str!("../chips/attiny1614/clkctrl.toml")),
    ("cpu", include_str!("../chips/attiny1614/cpu.toml")),
    ("cpuint", include_str!("../chips/attiny1614/cpuint.toml")),
    ("crcscan", include_str!("../chips/attiny1614/crcscan.toml")),
    ("dac", include_str!("../chips/attiny1614/dac.toml")),
    ("evsys", include_str!("../chips/attiny1614/evsys.toml")),
    ("gpio", include_str!("../chips/attiny1614/gpio.toml")),
    ("nvmctrl", include_str!("../chips/attiny1614/nvmctrl.toml")),
    ("port", include_str!("../chips/attiny1614/port.toml")),
    ("portmux", include_str!("../chips/attiny1614/portmux.toml")),
    ("rstctrl", include_str!("../chips/attiny1614/rstctrl.toml")),
    ("rtc", include_str!("../chips/attiny1614/rtc.toml")),
    ("sigrow", include_str!("../chips/attiny1614/sigrow.toml")),
    ("slpctrl", include_str!("../chips/attiny1614/slpctrl.toml")),
    ("spi", include_str!("../chips/attiny1614/spi.toml")),
    ("syscfg", include_str!("../chips/attiny1614/syscfg.toml")),
    ("tca", include_str!("../chips/attiny1614/tca.toml")),
    ("tcb", include_str!("../chips/attiny1614/tcb.toml")),
    ("tcd", include_str!("../chips/attiny1614/tcd.toml")),
    ("twi", include_str!("../chips/attiny1614/twi.toml")),
    ("usart", include_str!("../chips/attiny1614/usart.toml")),
    ("vport", include_str!("../chips/attiny1614/vport.toml")),
    ("vref", include_str!("../chips/attiny1614/vref.toml")),
    ("wdt", include_str!("../chips/attiny1614/wdt.toml")),
];

/// The chip file of the ATtiny202.
pub const ATTINY202: &str = include_str!("../chips/attiny1614/attiny202.toml");

/// The chip file of the ATtiny204.
pub const ATTINY204: &str = include_str!("../chips/attiny1614/attiny204.toml");

/// The chip file of the ATtiny402.
pub const ATTINY402: &str = include_str!("../chips/attiny1614/attiny402.toml");

/// The chip file of the ATtiny404.
pub const ATTINY404: &str = include_str!("../chips/attiny1614/attiny404.toml");

/// The chip file of the ATtiny406.
pub const ATTINY406: &str = include_str!("../chips/attiny1614/attiny406.toml");

/// The chip file of the ATtiny804.
pub const ATTINY804: &str = include_str!("../chips/attiny1614/attiny804.toml");

/// The chip file of the ATtiny806.
pub const ATTINY806: &str = include_str!("../chips/attiny1614/attiny806.toml");

/// The chip file of the ATtiny807.
pub const ATTINY807: &str = include_str!("../chips/attiny1614/attiny807.toml");

/// The chip file of the ATtiny1604.
pub const ATTINY1604: &str = include_str!("../chips/attiny1614/attiny1604.toml");

/// The chip file of the ATtiny1606.
pub const ATTINY1606: &str = include_str!("../chips/attiny1614/attiny1606.toml");

/// The chip file of the ATtiny1607.
pub const ATTINY1607: &str = include_str!("../chips/attiny1614/attiny1607.toml");

/// The chip file of the ATtiny212.
pub const ATTINY212: &str = include_str!("../chips/attiny1614/attiny212.toml");

/// The chip file of the ATtiny214.
pub const ATTINY214: &str = include_str!("../chips/attiny1614/attiny214.toml");

/// The chip file of the ATtiny412.
pub const ATTINY412: &str = include_str!("../chips/attiny1614/attiny412.toml");

/// The chip file of the ATtiny414.
pub const ATTINY414: &str = include_str!("../chips/attiny1614/attiny414.toml");

/// The chip file of the ATtiny416.
pub const ATTINY416: &str = include_str!("../chips/attiny1614/attiny416.toml");

/// The chip file of the ATtiny417.
pub const ATTINY417: &str = include_str!("../chips/attiny1614/attiny417.toml");

/// The chip file of the ATtiny814.
pub const ATTINY814: &str = include_str!("../chips/attiny1614/attiny814.toml");

/// The chip file of the ATtiny816.
pub const ATTINY816: &str = include_str!("../chips/attiny1614/attiny816.toml");

/// The chip file of the ATtiny817.
pub const ATTINY817: &str = include_str!("../chips/attiny1614/attiny817.toml");

/// The chip file of the ATtiny1614.
pub const ATTINY1614: &str = include_str!("../chips/attiny1614/attiny1614.toml");

/// The chip file of the ATtiny1616.
pub const ATTINY1616: &str = include_str!("../chips/attiny1614/attiny1616.toml");

/// The chip file of the ATtiny1617.
pub const ATTINY1617: &str = include_str!("../chips/attiny1614/attiny1617.toml");

/// The chip file of the ATtiny3216.
pub const ATTINY3216: &str = include_str!("../chips/attiny1614/attiny3216.toml");

/// The chip file of the ATtiny3217.
pub const ATTINY3217: &str = include_str!("../chips/attiny1614/attiny3217.toml");

/// A chip of the family from the text of its chip file, such as
/// [`ATTINY1614`] or an altered copy of it.
pub fn chip(text: &str) -> Result<Chip, Error> {
    microsim_desc::load(FAMILY, &KINDS, text)
}

/// The ATtiny202's description.
pub fn attiny202() -> Result<Chip, Error> {
    chip(ATTINY202)
}

/// The ATtiny204's description.
pub fn attiny204() -> Result<Chip, Error> {
    chip(ATTINY204)
}

/// The ATtiny402's description.
pub fn attiny402() -> Result<Chip, Error> {
    chip(ATTINY402)
}

/// The ATtiny404's description.
pub fn attiny404() -> Result<Chip, Error> {
    chip(ATTINY404)
}

/// The ATtiny406's description.
pub fn attiny406() -> Result<Chip, Error> {
    chip(ATTINY406)
}

/// The ATtiny804's description.
pub fn attiny804() -> Result<Chip, Error> {
    chip(ATTINY804)
}

/// The ATtiny806's description.
pub fn attiny806() -> Result<Chip, Error> {
    chip(ATTINY806)
}

/// The ATtiny807's description.
pub fn attiny807() -> Result<Chip, Error> {
    chip(ATTINY807)
}

/// The ATtiny1604's description.
pub fn attiny1604() -> Result<Chip, Error> {
    chip(ATTINY1604)
}

/// The ATtiny1606's description.
pub fn attiny1606() -> Result<Chip, Error> {
    chip(ATTINY1606)
}

/// The ATtiny1607's description.
pub fn attiny1607() -> Result<Chip, Error> {
    chip(ATTINY1607)
}

/// The ATtiny212's description.
pub fn attiny212() -> Result<Chip, Error> {
    chip(ATTINY212)
}

/// The ATtiny214's description.
pub fn attiny214() -> Result<Chip, Error> {
    chip(ATTINY214)
}

/// The ATtiny412's description.
pub fn attiny412() -> Result<Chip, Error> {
    chip(ATTINY412)
}

/// The ATtiny414's description.
pub fn attiny414() -> Result<Chip, Error> {
    chip(ATTINY414)
}

/// The ATtiny416's description.
pub fn attiny416() -> Result<Chip, Error> {
    chip(ATTINY416)
}

/// The ATtiny417's description.
pub fn attiny417() -> Result<Chip, Error> {
    chip(ATTINY417)
}

/// The ATtiny814's description.
pub fn attiny814() -> Result<Chip, Error> {
    chip(ATTINY814)
}

/// The ATtiny816's description.
pub fn attiny816() -> Result<Chip, Error> {
    chip(ATTINY816)
}

/// The ATtiny817's description.
pub fn attiny817() -> Result<Chip, Error> {
    chip(ATTINY817)
}

/// The ATtiny1614's description.
pub fn attiny1614() -> Result<Chip, Error> {
    chip(ATTINY1614)
}

/// The ATtiny1616's description.
pub fn attiny1616() -> Result<Chip, Error> {
    chip(ATTINY1616)
}

/// The ATtiny1617's description.
pub fn attiny1617() -> Result<Chip, Error> {
    chip(ATTINY1617)
}

/// The ATtiny3216's description.
pub fn attiny3216() -> Result<Chip, Error> {
    chip(ATTINY3216)
}

/// The ATtiny3217's description.
pub fn attiny3217() -> Result<Chip, Error> {
    chip(ATTINY3217)
}
