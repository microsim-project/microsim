//! The STM32F4 series, from its description files in `chips/f4`.
//!
//! The files cite their sources: the reference manual RM0383 and the
//! datasheet of each chip, such as DS10314 for the STM32F411xE.
//!
//! The series has a Cortex-M4 core, so its chips are built as a
//! [`v7m::Mcu`](microsim_arm::v7m::Mcu).

use microsim_desc::Chip;

use crate::clocks::{FlashLimits, apb_of};
use crate::memory_map::MemoryMap;
use crate::{
    Constructor, Context, Description, Direction, Error, Family, Model, PeripheralDescription, adc,
    crc, dbg, dma, exti, flash, gate, gpio, hsi, i2c, iwdg, pwr, rcc, reset, rtc, signature, spi,
    syscfg, timer, usart, wwdg,
};

/// The family file.
const FAMILY: &str = include_str!("../chips/f4/family.toml");

/// Every kind of peripheral in the series, by name.
const KINDS: &[(&str, &str)] = &[
    ("adc", include_str!("../chips/f4/adc.toml")),
    ("crc", include_str!("../chips/f4/crc.toml")),
    ("dbgmcu", include_str!("../chips/f4/dbgmcu.toml")),
    ("dma", include_str!("../chips/f4/dma.toml")),
    ("exti", include_str!("../chips/f4/exti.toml")),
    ("flash", include_str!("../chips/f4/flash.toml")),
    ("gpio", include_str!("../chips/f4/gpio.toml")),
    ("i2c", include_str!("../chips/f4/i2c.toml")),
    ("i2sext", include_str!("../chips/f4/i2sext.toml")),
    ("iwdg", include_str!("../chips/f4/iwdg.toml")),
    ("otg_fs", include_str!("../chips/f4/otg_fs.toml")),
    ("pwr", include_str!("../chips/f4/pwr.toml")),
    ("rcc", include_str!("../chips/f4/rcc.toml")),
    ("rtc", include_str!("../chips/f4/rtc.toml")),
    ("sdio", include_str!("../chips/f4/sdio.toml")),
    ("spi", include_str!("../chips/f4/spi.toml")),
    ("syscfg", include_str!("../chips/f4/syscfg.toml")),
    ("tim1", include_str!("../chips/f4/tim1.toml")),
    ("tim10", include_str!("../chips/f4/tim10.toml")),
    ("tim11", include_str!("../chips/f4/tim11.toml")),
    ("tim2", include_str!("../chips/f4/tim2.toml")),
    ("tim3", include_str!("../chips/f4/tim3.toml")),
    ("tim9", include_str!("../chips/f4/tim9.toml")),
    ("usart", include_str!("../chips/f4/usart.toml")),
    ("wwdg", include_str!("../chips/f4/wwdg.toml")),
];

const STM32F411XE_FILE: &str = include_str!("../chips/f4/stm32f411xe.toml");

/// A chip of the series, from its chip file `chip` and the series' family
/// and kind files.
pub fn load(chip: &str) -> Result<Chip, Error> {
    Ok(microsim_desc::load(FAMILY, KINDS, chip)?)
}

/// The STM32F411xE, as its description files give it.
pub fn stm32f411xe() -> Result<Chip, Error> {
    load(STM32F411XE_FILE)
}

/// The model for a kind of peripheral of the series, if there is one.
pub(crate) fn model(kind: &str) -> Option<Model> {
    let optional = if kind == "rtc" { rtc::BACKUP_REGISTERS } else { &[] };
    let (add, registers, signals): (Constructor, _, &[_]) = match kind {
        "adc" => (adc::f4::add, adc::f4::REGISTERS, &[]),
        "crc" => (crc::fixed::add, crc::fixed::REGISTERS, &[]),
        "dbgmcu" => (dbg::f4::add, dbg::f4::REGISTERS, &[]),
        "dma" => (dma::f4::add, dma::f4::REGISTERS, &[]),
        "exti" => (exti::f4::add, exti::f4::REGISTERS, &[]),
        "flash" => (flash::f4::add, flash::f4::REGISTERS, &[]),
        "gpio" => (gpio::add, gpio::F4_REGISTERS, &[]),
        "i2c" => (i2c::f4::add, i2c::f4::REGISTERS, i2c::f4::SIGNALS),
        "iwdg" => (iwdg::f4_add, iwdg::F4_REGISTERS, &[]),
        "pwr" => (pwr::f4::add, pwr::f4::REGISTERS, &[]),
        "rcc" => (
            rcc::f4::add,
            rcc::f4::REGISTERS,
            &[("MCO_1", Direction::Out), ("MCO_2", Direction::Out)],
        ),
        "rtc" => (RTC, rtc::F4_REGISTERS, &[]),
        "spi" => (spi::f4::add, spi::f4::REGISTERS, spi::f4::SIGNALS),
        "syscfg" => (syscfg::f4::add, syscfg::f4::REGISTERS, &[]),
        "tim1" => (TIM1, timer::F4_TIM1_REGISTERS, timer::F4_TIM1_SIGNALS),
        "tim2" => (TIM2, timer::F4_TIM2_REGISTERS, timer::TIM3_SIGNALS),
        "tim3" => (TIM3, timer::F3_TIM3_REGISTERS, timer::TIM3_SIGNALS),
        "tim9" => (TIM9, timer::F4_TIM9_REGISTERS, timer::F4_TIM9_SIGNALS),
        "tim10" => (TIM10, timer::F4_TIM10_REGISTERS, timer::TIM14_SIGNALS),
        "tim11" => (TIM11, timer::F4_TIM11_REGISTERS, timer::TIM14_SIGNALS),
        "usart" => (usart::f4::add, usart::f4::REGISTERS, usart::f4::SIGNALS),
        "wwdg" => (wwdg::f3_add, wwdg::REGISTERS, &[]),
        _ => return None,
    };
    Some(Model { add, registers, signals, optional, unraised: &[] })
}

/// The RTC, of the STM32F4's layout.
const RTC: Constructor = |description, chip, cx| rtc::add(&rtc::F4, description, chip, cx);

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

const TIM1: Constructor =
    |description, chip, cx| timer_add(&timer::f4::TIM1, description, chip, cx);

/// TIM2 and TIM5, which share their kind, but not their triggers and remaps.
const TIM2: Constructor = |description, chip, cx| {
    let caps = if description.name == "TIM5" { &timer::f4::TIM5 } else { &timer::f4::TIM2 };
    timer_add(caps, description, chip, cx);
};

/// TIM3 and TIM4, which share their kind, but not their triggers.
const TIM3: Constructor = |description, chip, cx| {
    let caps = if description.name == "TIM4" { &timer::f4::TIM4 } else { &timer::f4::TIM3 };
    timer_add(caps, description, chip, cx);
};

const TIM9: Constructor =
    |description, chip, cx| timer_add(&timer::f4::TIM9, description, chip, cx);
const TIM10: Constructor =
    |description, chip, cx| timer_add(&timer::f4::TIM10, description, chip, cx);
const TIM11: Constructor =
    |description, chip, cx| timer_add(&timer::f4::TIM11, description, chip, cx);

impl Family {
    pub const F4: Family = Family {
        name: "STM32F4",
        model,
        flash_limits: FlashLimits::F4,
        // DS10314 rev 8 table 8.
        lse_signals: ["OSC32_IN", "OSC32_OUT"],
        hse_signals: &[["OSC_IN", "OSC_OUT"]],
        // RM0383 rev 4 table 9: "WDG_SW Bit 5 0: Hardware watchdog 1: Software
        // watchdog".
        watchdog_option: "WDG_SW",
        // Section 3.6.1. RCC refuses Stop and Standby, so what nRST_STDBY and
        // nRST_STOP do as the chip enters them does not come up.
        modelled_options: &["RDP", "nWRP", "nRST_STDBY", "nRST_STOP"],
        // DS10314 rev 8 table 39.
        hsi: hsi::Symbols { hz: 16_000_000, frequency: "fHSI", start_up: "tsu(HSI)" },
        msi: None,
        // DS10314 rev 8 table 40.
        lsi_start_up: "tsu(LSI)",
        // RM0383 rev 4 table 9 has no such option: NRST is a pin of its own.
        nrst_option: "NRST_MODE",
        nrst_mode: |_| Err("the STM32F4 has no option NRST_MODE".into()),
        // DS10314 rev 8 table 56.
        nrst_pulse: Some("VNF(NRST)"),
        reset: reset::Traits::STM32,
        remaps: &[],
        strengths: &[],
        stops: None,
        freezes: gate::freezes,
        lsco_over_port: false,
        rtc_domain_output: Some("power_switch"),
        factory: &[],
        calibration: signature::f4,
        unique_id: Some(signature::F4),
        memory_map: MemoryMap::PLAIN,
        // An STM32F411RET6 takes a cycle more for a load from its SRAM right
        // after a store there. No document says so.
        memories_add: |_, cx| {
            cx.builder.store_delays(&["ram"]);
        },
        options_check: |_, _| Ok(()),
        temperature_sensor: true,
    };
}
