//! The STM32C0 series, from its description files in `chips/c0`.
//!
//! The files cite their sources: the reference manual RM0490 and the
//! datasheet of each chip, such as DS13867 for the STM32C031.

use microsim_desc::Chip;

use crate::{
    Constructor, Direction, Error, Model, common_model, dma, dmamux, exti, pwr, rcc, rtc, syscfg,
    timer,
};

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
    Ok(microsim_desc::load(FAMILY, KINDS, file)?)
}

/// The model for a kind of peripheral of the series, if there is one.
pub(crate) fn model(kind: &str) -> Option<Model> {
    let (add, registers, signals): (Constructor, _, &[_]) = match kind {
        // The peripherals' DMA requests reach the DMA through the DMAMUX, and
        // no pin.
        "dma" => (dma::add, dma::REGISTERS, &[]),
        "dmamux" => (dmamux::add, dmamux::REGISTERS, &[]),
        "exti" => (exti::add, exti::REGISTERS, &[]),
        "pwr" => (PWR, pwr::C0_REGISTERS, &[]),
        "rcc" => {
            (rcc::add_c0, rcc::REGISTERS, &[("MCO", Direction::Out), ("MCO2", Direction::Out)])
        }
        // The timestamp, the reference clock and the outputs are refused.
        "rtc" => (RTC, rtc::REGISTERS, &[]),
        "syscfg" => (syscfg::add, syscfg::REGISTERS, &[]),
        "tim1" => (TIM1, timer::TIM1_REGISTERS, timer::TIM1_SIGNALS),
        "tim3" => (TIM3, timer::TIM3_REGISTERS, timer::TIM3_SIGNALS),
        "tim14" => (TIM14, timer::TIM14_REGISTERS, timer::TIM14_SIGNALS),
        "tim16" => (TIM16, timer::TIM16_REGISTERS, timer::TIM16_SIGNALS),
        _ => return common_model(kind),
    };
    Some(Model { add, registers, signals, optional: &[], unraised: &[] })
}

const PWR: Constructor = |description, chip, cx| pwr::add(&pwr::C0, description, chip, cx);
const RTC: Constructor = |description, chip, cx| rtc::add(&rtc::C0, description, chip, cx);
const TIM1: Constructor = |description, _, cx| timer::add(&timer::c0::TIM1, description, cx);
const TIM3: Constructor = |description, _, cx| timer::add(&timer::c0::TIM3, description, cx);
const TIM14: Constructor = |description, _, cx| timer::add(&timer::c0::TIM14, description, cx);
const TIM16: Constructor = |description, _, cx| {
    let is_tim17 = description.name == "TIM17";
    let caps = if is_tim17 { &timer::c0::TIM17 } else { &timer::c0::TIM16 };
    timer::add(caps, description, cx);
};
