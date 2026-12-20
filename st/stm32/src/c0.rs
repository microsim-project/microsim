//! The STM32C0 series, from its description files in `chips/c0`.
//!
//! The files cite their sources: the reference manual RM0490 and the
//! datasheet of each chip, such as DS13867 for the STM32C031.

use microsim_chipdesc::Chip;

use crate::Error;

/// The family file.
const FAMILY: &str = include_str!("../chips/c0/family.toml");

/// Every kind of peripheral in the series, by name.
const KINDS: &[(&str, &str)] = &[
    ("adc", include_str!("../chips/c0/adc.toml")),
    ("crc", include_str!("../chips/c0/crc.toml")),
    ("dbg", include_str!("../chips/c0/dbg.toml")),
    ("dma", include_str!("../chips/c0/dma.toml")),
    ("dmamux", include_str!("../chips/c0/dmamux.toml")),
    ("exti", include_str!("../chips/c0/exti.toml")),
    ("flash", include_str!("../chips/c0/flash.toml")),
    ("gpio", include_str!("../chips/c0/gpio.toml")),
    ("i2c", include_str!("../chips/c0/i2c.toml")),
    ("iwdg", include_str!("../chips/c0/iwdg.toml")),
    ("pwr", include_str!("../chips/c0/pwr.toml")),
    ("rcc", include_str!("../chips/c0/rcc.toml")),
    ("rtc", include_str!("../chips/c0/rtc.toml")),
    ("spi", include_str!("../chips/c0/spi.toml")),
    ("syscfg", include_str!("../chips/c0/syscfg.toml")),
    ("tim1", include_str!("../chips/c0/tim1.toml")),
    ("tim14", include_str!("../chips/c0/tim14.toml")),
    ("tim16", include_str!("../chips/c0/tim16.toml")),
    ("tim3", include_str!("../chips/c0/tim3.toml")),
    ("usart", include_str!("../chips/c0/usart.toml")),
    ("wwdg", include_str!("../chips/c0/wwdg.toml")),
];

const STM32C031_FILE: &str = include_str!("../chips/c0/stm32c031.toml");

/// The STM32C031x4/x6, as its description files give it.
pub fn stm32c031() -> Result<Chip, Error> {
    chip(STM32C031_FILE)
}

/// The STM32C031x4/x6 as its description files give it, with `edit` applied
/// to its chip file.
#[cfg(test)]
pub(crate) fn stm32c031_edited(edit: impl Fn(&str) -> String) -> Result<Chip, Error> {
    chip(&edit(STM32C031_FILE))
}

/// The chip that `file` describes.
fn chip(file: &str) -> Result<Chip, Error> {
    Ok(microsim_chipdesc::load(FAMILY, KINDS, file)?)
}
