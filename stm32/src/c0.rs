//! The STM32C0 series, from its description files in `chips/c0`.
//!
//! The files cite their sources: the reference manual RM0490 and the
//! datasheet of each chip, such as DS13867 for the STM32C031.

use std::sync::LazyLock;

use microsim_chipdesc::Chip;

use crate::{Description, Error, Family};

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
    Ok(microsim_chipdesc::load(FAMILY, KINDS, STM32C031_FILE)?)
}

/// A part of the STM32C031, such as `"STM32C031F6P"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::C0, &stm32c031()?, name)
}

/// The STM32C031 with 32 KiB of flash and 12 KiB of RAM in an LQFP48, the
/// STM32C031C6T, whose pins carry every pad.
pub static STM32C031: LazyLock<Description> =
    LazyLock::new(|| part("STM32C031C6T").expect("the STM32C031C6T can be built"));

#[cfg(test)]
mod tests {
    use super::*;

    /// DS13867 rev 4 table 12: the TSSOP20 has PB7 on pin 1 but no PB10,
    /// and no package has PC0.
    #[test]
    fn a_part_has_only_the_pins_of_its_package() {
        let tssop20 = crate::standalone(&part("STM32C031F6P").unwrap()).unwrap();
        assert!(tssop20.pin("PB7").is_ok());
        assert!(tssop20.pin("PB10").is_err());
        let lqfp48 = crate::standalone(&STM32C031).unwrap();
        assert!(lqfp48.pin("PB10").is_ok());
        assert!(lqfp48.pin("PC0").is_err());
    }

    /// DS13867 rev 4 table 2: 16 Kbytes of flash on the x4 parts, 32 on the
    /// x6, and 12 Kbytes of SRAM on both.
    #[test]
    fn a_part_has_the_flash_of_its_size() {
        let x4 = part("STM32C031K4T").unwrap();
        assert_eq!((x4.flash, x4.ram), ((0x0800_0000, 0x4000), (0x2000_0000, 0x3000)));
        assert_eq!(STM32C031.flash, (0x0800_0000, 0x8000));
    }

    #[test]
    fn a_part_the_chip_does_not_have_is_refused() {
        let error = part("STM32C031F8P").unwrap_err();
        assert_eq!(error.message, "STM32C031 has no part STM32C031F8P");
    }
}
