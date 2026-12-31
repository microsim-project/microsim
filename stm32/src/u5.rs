//! The STM32U5 series, from its description files in `chips/u5`.
//!
//! The files cite their sources: the reference manual RM0456 and the
//! datasheet of each chip: DS14217 for the STM32U535xx and DS14216 for the
//! STM32U545xx.
//!
//! The series has a Cortex-M33 core, so its chips are built as a
//! [`v8m::Mcu`](microsim_arm::v8m::Mcu).

use microsim_desc::Chip;

use crate::clocks::apb_of;
use crate::{
    Constructor, Context, Description, Direction, Error, Model, ModelledRegister,
    PeripheralDescription, adc, aes, comp, cordic, crc, crs, dac, dbg, dcache, dlyb, dma, exti,
    fdcan, flash, fmac, gpio, hash, i2c, icache, iwdg, lpgpio, lptim, octospi, opamp, otfdec, pka,
    pwr, ramcfg, rcc, rng, rtc, saes, sdmmc, spi, syscfg, tamp, timer, usart, usb, vrefbuf, wwdg,
};

/// The family file.
const FAMILY: &str = include_str!("../chips/u5/family.toml");

/// Every kind of peripheral in the series, by name.
const KINDS: &[(&str, &str)] = &[
    ("adc", include_str!("../chips/u5/adc.toml")),
    ("adc4", include_str!("../chips/u5/adc4.toml")),
    ("adc_common", include_str!("../chips/u5/adc_common.toml")),
    ("adf", include_str!("../chips/u5/adf.toml")),
    ("aes", include_str!("../chips/u5/aes.toml")),
    ("comp", include_str!("../chips/u5/comp.toml")),
    ("cordic", include_str!("../chips/u5/cordic.toml")),
    ("crc", include_str!("../chips/u5/crc.toml")),
    ("crs", include_str!("../chips/u5/crs.toml")),
    ("dac", include_str!("../chips/u5/dac.toml")),
    ("dbgmcu", include_str!("../chips/u5/dbgmcu.toml")),
    ("dcache", include_str!("../chips/u5/dcache.toml")),
    ("dcmi", include_str!("../chips/u5/dcmi.toml")),
    ("dlyb", include_str!("../chips/u5/dlyb.toml")),
    ("exti", include_str!("../chips/u5/exti.toml")),
    ("fdcan", include_str!("../chips/u5/fdcan.toml")),
    ("flash", include_str!("../chips/u5/flash.toml")),
    ("fmac", include_str!("../chips/u5/fmac.toml")),
    ("gpdma", include_str!("../chips/u5/gpdma.toml")),
    ("gpio", include_str!("../chips/u5/gpio.toml")),
    ("gtzc1_mpcbb", include_str!("../chips/u5/gtzc1_mpcbb.toml")),
    ("gtzc1_tzic", include_str!("../chips/u5/gtzc1_tzic.toml")),
    ("gtzc1_tzsc", include_str!("../chips/u5/gtzc1_tzsc.toml")),
    ("gtzc2_mpcbb4", include_str!("../chips/u5/gtzc2_mpcbb4.toml")),
    ("gtzc2_tzic", include_str!("../chips/u5/gtzc2_tzic.toml")),
    ("gtzc2_tzsc", include_str!("../chips/u5/gtzc2_tzsc.toml")),
    ("hash", include_str!("../chips/u5/hash.toml")),
    ("i2c", include_str!("../chips/u5/i2c.toml")),
    ("icache", include_str!("../chips/u5/icache.toml")),
    ("iwdg", include_str!("../chips/u5/iwdg.toml")),
    ("lpdma", include_str!("../chips/u5/lpdma.toml")),
    ("lpgpio", include_str!("../chips/u5/lpgpio.toml")),
    ("lptim", include_str!("../chips/u5/lptim.toml")),
    ("lpuart", include_str!("../chips/u5/lpuart.toml")),
    ("mdf", include_str!("../chips/u5/mdf.toml")),
    ("octospi", include_str!("../chips/u5/octospi.toml")),
    ("opamp", include_str!("../chips/u5/opamp.toml")),
    ("otfdec", include_str!("../chips/u5/otfdec.toml")),
    ("pka", include_str!("../chips/u5/pka.toml")),
    ("pssi", include_str!("../chips/u5/pssi.toml")),
    ("pwr", include_str!("../chips/u5/pwr.toml")),
    ("ramcfg", include_str!("../chips/u5/ramcfg.toml")),
    ("rcc", include_str!("../chips/u5/rcc.toml")),
    ("rng", include_str!("../chips/u5/rng.toml")),
    ("rtc", include_str!("../chips/u5/rtc.toml")),
    ("saes", include_str!("../chips/u5/saes.toml")),
    ("sai", include_str!("../chips/u5/sai.toml")),
    ("sdmmc", include_str!("../chips/u5/sdmmc.toml")),
    ("spi", include_str!("../chips/u5/spi.toml")),
    ("syscfg", include_str!("../chips/u5/syscfg.toml")),
    ("tamp", include_str!("../chips/u5/tamp.toml")),
    ("tim1", include_str!("../chips/u5/tim1.toml")),
    ("tim15", include_str!("../chips/u5/tim15.toml")),
    ("tim16", include_str!("../chips/u5/tim16.toml")),
    ("tim2", include_str!("../chips/u5/tim2.toml")),
    ("tim6", include_str!("../chips/u5/tim6.toml")),
    ("tsc", include_str!("../chips/u5/tsc.toml")),
    ("usart", include_str!("../chips/u5/usart.toml")),
    ("usb", include_str!("../chips/u5/usb.toml")),
    ("vrefbuf", include_str!("../chips/u5/vrefbuf.toml")),
    ("wwdg", include_str!("../chips/u5/wwdg.toml")),
];

const STM32U535_FILE: &str = include_str!("../chips/u5/stm32u535.toml");
const STM32U545_FILE: &str = include_str!("../chips/u5/stm32u545.toml");

/// A chip of the series, from its chip file `chip` and the series' family
/// and kind files.
pub fn load(chip: &str) -> Result<Chip, Error> {
    Ok(microsim_desc::load(FAMILY, KINDS, chip)?)
}

/// The STM32U535xx, as its description files give it.
pub fn stm32u535() -> Result<Chip, Error> {
    load(STM32U535_FILE)
}

/// The STM32U545xx, as its description files give it.
pub fn stm32u545() -> Result<Chip, Error> {
    load(STM32U545_FILE)
}

/// What [`extras`] gives.
type Extras = (&'static [ModelledRegister], &'static [(&'static str, Direction)]);

/// The model for a kind of peripheral of the series, if there is one.
pub(crate) fn model(kind: &str) -> Option<Model> {
    // The interrupts of secure code, which TrustZone, off, never requests
    // (RM0456 rev 7 table 118), and those of EXTI lines without a model.
    let unraised: &[_] = match kind {
        "exti" => exti::u5::UNRAISED,
        "flash" | "rcc" | "rtc" => &["S"],
        _ => &[],
    };
    let (add, registers): (Constructor, _) = match kind {
        "adc" => (adc::adc1::add, adc::adc1::REGISTERS),
        "adc_common" => (adc::adc1::common_add, adc::adc1::COMMON_REGISTERS),
        "adc4" => (adc::adc4::add, adc::adc4::REGISTERS),
        "comp" => (comp::add, comp::REGISTERS),
        "cordic" => (cordic::add, cordic::REGISTERS),
        "crc" => (crc::add, crc::REGISTERS),
        "crs" => (crs::add, crs::REGISTERS),
        "dac" => (dac::u5::add, dac::u5::REGISTERS),
        "dbgmcu" => (dbg::u5::add, dbg::u5::REGISTERS),
        "dcache" => (dcache::add, dcache::REGISTERS),
        "dlyb" => (dlyb::add, dlyb::REGISTERS),
        "exti" => (exti::u5::add, exti::u5::REGISTERS),
        "flash" => (flash::u5::add, flash::u5::REGISTERS),
        "gpdma" => (dma::u5::add, dma::u5::REGISTERS),
        "fdcan" => (fdcan::add, fdcan::REGISTERS),
        "fmac" => (fmac::add, fmac::REGISTERS),
        "gpio" => (gpio::add, gpio::REGISTERS),
        "lpdma" => (dma::u5::add, dma::u5::LPDMA_REGISTERS),
        "lpgpio" => (lpgpio::add, lpgpio::REGISTERS),
        "lptim" => (lptim::u5::add, lptim::u5::REGISTERS),
        "lpuart" => (usart::u5_add, usart::LPUART_REGISTERS),
        "usart" => (usart::u5_add, usart::REGISTERS),
        "aes" => (aes::add, aes::REGISTERS),
        "hash" => (hash::add, hash::REGISTERS),
        "i2c" => (i2c::u5_add, i2c::REGISTERS),
        "icache" => (icache::add, icache::REGISTERS),
        "iwdg" => (iwdg::u5::add, iwdg::REGISTERS),
        "octospi" => (octospi::add, octospi::REGISTERS),
        "sdmmc" => (sdmmc::add, sdmmc::REGISTERS),
        "opamp" => (opamp::add, opamp::REGISTERS),
        "otfdec" => (otfdec::add, otfdec::REGISTERS),
        "pka" => (pka::add, pka::REGISTERS),
        "pwr" => (pwr::u5::add, pwr::u5::REGISTERS),
        "ramcfg" => (ramcfg::add, ramcfg::REGISTERS),
        "rcc" => (rcc::u5::add, rcc::u5::REGISTERS),
        "rng" => (rng::add, rng::REGISTERS),
        "rtc" => (RTC, rtc::U5_REGISTERS),
        "saes" => (saes::add, saes::REGISTERS),
        "spi" => (spi::u5::add, spi::u5::REGISTERS),
        "syscfg" => (syscfg::u5::add, syscfg::u5::REGISTERS),
        "tamp" => (tamp::u5::add, tamp::u5::REGISTERS),
        "tim1" => (TIM1, timer::u5::TIM1_REGISTERS),
        "tim15" => (TIM15, timer::u5::TIM15_REGISTERS),
        "tim16" => (TIM16, timer::u5::TIM16_REGISTERS),
        "tim2" => (TIM2, timer::u5::TIM2_REGISTERS),
        "tim6" => (TIM6, timer::G0_TIM6_REGISTERS),
        "usb" => (usb::add, usb::REGISTERS),
        "vrefbuf" => (vrefbuf::add, vrefbuf::REGISTERS),
        "wwdg" => (wwdg::add, wwdg::REGISTERS),
        _ => return None,
    };
    let (optional, signals) = extras(kind);
    Some(Model { add, registers, optional, signals, unraised })
}

/// The registers that only some of a kind of peripheral have, and the signals
/// of its model.
fn extras(kind: &str) -> Extras {
    match kind {
        "comp" => (&[], comp::SIGNALS),
        "crs" => (&[], &[("SYNC", Direction::In)]),
        "fdcan" => (&[], fdcan::SIGNALS),
        "gpio" => (gpio::U5_REGISTERS, &[]),
        // SMBA is SMBus's, which the model refuses.
        "i2c" => (i2c::U5_REGISTERS, &[("SCL", Direction::Both), ("SDA", Direction::Both)]),
        "iwdg" => (iwdg::u5::EXTRA_REGISTERS, &[]),
        "lpgpio" => (&[], lpgpio::SIGNALS),
        "lptim" => (&[], lptim::u5::SIGNALS),
        "octospi" => (&[], octospi::SIGNALS),
        "sdmmc" => (&[], sdmmc::SIGNALS),
        "rcc" => (&[], &[("MCO", Direction::Out)]),
        "spi" => (&[], spi::u5::SIGNALS),
        "tim1" => (&[], timer::u5::TIM1_SIGNALS),
        "tim15" => (&[], timer::TIM15_SIGNALS),
        "tim16" => (&[], timer::TIM16_SIGNALS),
        "tim2" => (&[], timer::TIM3_SIGNALS),
        "lpuart" | "usart" => {
            let signals = &[
                ("TX", Direction::Out),
                ("RX", Direction::In),
                ("CTS", Direction::In),
                ("RTS_DE", Direction::Out),
            ];
            (usart::U5_REGISTERS, signals)
        }
        "usb" => (&[], usb::SIGNALS),
        _ => (&[], &[]),
    }
}

/// Add a timer with `caps`, on the APB whose enable register gates it.
fn timer_add(
    caps: &'static timer::Capabilities,
    description: &PeripheralDescription,
    chip: &Description,
    cx: &mut Context,
) {
    let apb = apb_of(chip, &description.name).expect("a timer is on an APB");
    timer::add_on(caps, description, apb, cx);
}

/// TIM2 to TIM5, which share their kind, but not their triggers and sources.
const TIM2: Constructor = |description, chip, cx| {
    let caps = match description.name.as_str() {
        "TIM3" => &timer::u5::TIM3,
        "TIM4" => &timer::u5::TIM4,
        "TIM5" => &timer::u5::TIM5,
        _ => &timer::u5::TIM2,
    };
    timer_add(caps, description, chip, cx);
};
const TIM6: Constructor =
    |description, chip, cx| timer_add(&timer::u5::TIM6, description, chip, cx);
const TIM15: Constructor =
    |description, chip, cx| timer_add(&timer::u5::TIM15, description, chip, cx);
const TIM16: Constructor =
    |description, chip, cx| timer_add(&timer::u5::TIM16, description, chip, cx);

/// The RTC, of the STM32U5's layout.
const RTC: Constructor = |description, chip, cx| rtc::add(&rtc::U5, description, chip, cx);

/// TIM1 and TIM8, which share their kind, but not their triggers.
const TIM1: Constructor = |description, chip, cx| {
    let caps = if description.name == "TIM8" { &timer::u5::TIM8 } else { &timer::u5::TIM1 };
    timer_add(caps, description, chip, cx);
};
