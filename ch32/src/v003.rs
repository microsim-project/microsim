//! The CH32V003 series, from its description files in `chips/v003`.
//!
//! The files cite their sources: the CH32V003 Reference Manual V1.9 and the
//! CH32V003 Datasheet V1.8.

use microsim_desc::Chip;
use microsim_stm32::clocks::FlashLimits;
use microsim_stm32::hsi::Symbols;
use microsim_stm32::memory_map::{MemoryMap, Unmodelled};
use microsim_stm32::reset::{NrstMode, Traits};
use microsim_stm32::signature::UniqueId;
use microsim_stm32::{Error, Family, Model};

use crate::{
    adc, afio, dm, dma, exten, exti, flash, gpio, i2c, iwdg, pwr, rcc, spi, timer, usart, wwdg,
};

/// The CH32V003's family.
pub const FAMILY: Family = Family {
    name: "CH32V003",
    model,
    // Reference manual V1.9 section 16.3.1: LATENCY 0 is for a SYSCLK of up to
    // 24 MHz, and 1 for one of up to 48 MHz.
    flash_limits: FlashLimits::new(&[&[24_000_000, 48_000_000]]),
    // The chip has no LSE.
    lse_signals: ["OSC32_IN", "OSC32_OUT"],
    // Datasheet V1.8 table 2-1.
    hse_signals: &[["OSCI", "OSCO"]],
    // Reference manual V1.9 table 16-4.
    watchdog_option: "IWDGSW",
    // START_MODE only counts with a program in the system memory: see
    // `crate::ch32v003`.
    modelled_options: &["DATA0", "DATA1", "RDP", "WRPR0", "WRPR1", "START_MODE", "STANDYRST"],
    // Datasheet V1.8 table 3-11.
    hsi: Symbols { hz: 24_000_000, frequency: "fHSI", start_up: "tSU(HSI)" },
    msi: None,
    // Datasheet V1.8 table 3-12.
    lsi_start_up: "tSU(LSI)",
    nrst_option: "RST_MODE",
    nrst_mode: |value| Ok(nrst_mode(value)),
    // TODO: measure on hardware which pulses the pin filters. No document says.
    nrst_pulse: None,
    // Reference manual V1.9 figure 3-1 has no internal reset drive NRST.
    // TODO: measure on hardware whether PD7 is a GPIO pin during the power-on
    // reset if RST_MODE is 11.
    reset: Traits {
        load_cycles: 0,
        shows_power_on: false,
        has_brown_out: false,
        other: Some("tRSTTEMPO(other)"),
    },
    remaps: &[],
    strengths: &[],
    stops: Some(pwr::stops),
    freezes: |_| false,
    lsco_over_port: false,
    rtc_domain_output: None,
    factory: &[],
    // Reference manual V1.9 section 15.2.1: the size of the flash in Kbytes.
    // TODO: check on hardware what the half-word after it reads. It is 0 here.
    calibration: |device, _| {
        let id = chip_id(&device.name).map(|id| (0x1FFF_F7C4, id));
        id.into_iter().chain([(0x1FFF_F7E0, device.flash.1 >> 10)]).collect()
    },
    // Section 15.2.2. The ID is made up.
    unique_id: Some(UniqueId { address: 0x1FFF_F7E8, default: b"SIM000000001" }),
    memory_map: MemoryMap {
        // Section 1.2, figure 1-2.
        unmodelled: &[
            Unmodelled {
                name: "vendor bytes",
                ranges: &[(0x1FFF_F7C0, 0x1FFF_F7C3)],
                what: "the vendor's bytes, which no document describes",
            },
            // DMSTATUS_SENTINEL in ch32fun's ch32v003hw.h, which it has read 0
            // if a debugger is attached. No document has it.
            // TODO: measure on hardware what it reads without one.
            Unmodelled {
                name: "debugger sentinel",
                ranges: &[(0xE000_00FC, 0xE000_00FF)],
                what: "the word that says whether a debugger is attached",
            },
        ],
        ..MemoryMap::PLAIN
    },
    memories_add: |_, _| {},
    options_check: |_, _| Ok(()),
    temperature_sensor: false,
};

/// The model for a kind of peripheral of the series, if there is one.
fn model(kind: &str) -> Option<Model> {
    let (add, registers): (microsim_stm32::Constructor, _) = match kind {
        "adc" => (adc::add, adc::REGISTERS),
        "afio" => (afio::add, afio::REGISTERS),
        "dm" => (dm::add, dm::REGISTERS),
        "dma" => (dma::add, dma::REGISTERS),
        "exten" => (exten::add, exten::REGISTERS),
        "exti" => (exti::add, exti::REGISTERS),
        "flash" => (flash::add, flash::REGISTERS),
        "gpio" => (gpio::add, gpio::REGISTERS),
        "i2c" => (i2c::add, i2c::REGISTERS),
        "iwdg" => (iwdg::add, iwdg::REGISTERS),
        "pwr" => (pwr::add, pwr::REGISTERS),
        "rcc" => (rcc::add, rcc::REGISTERS),
        "spi" => (spi::add, spi::REGISTERS),
        "tim1" => (timer::tim1_add, timer::TIM1_REGISTERS),
        "tim2" => (timer::tim2_add, timer::TIM2_REGISTERS),
        "usart" => (usart::add, usart::REGISTERS),
        "wwdg" => (wwdg::add, wwdg::REGISTERS),
        _ => return None,
    };
    let signals = match kind {
        "adc" => adc::SIGNALS,
        "i2c" => i2c::SIGNALS,
        "spi" => spi::SIGNALS,
        "tim1" => timer::TIM1_SIGNALS,
        "tim2" => timer::TIM2_SIGNALS,
        "usart" => usart::SIGNALS,
        _ => &[],
    };
    Some(Model { add, registers, signals, optional: &[], unraised: &[] })
}

/// The chip ID of the part `name`, among the vendor's bytes, which the manual
/// does not describe.
///
/// DBGMCU_GetCHIPID in `ch32v00x_dbgmcu.c` V1.0.1 of WCH's SDK has it, such as
/// 0x003005x0 for a CH32V003F4P. It does not say what the x is, which is 0
/// here.
// TODO: read it on hardware.
fn chip_id(name: &str) -> Option<u32> {
    let parts = [
        ("CH32V003F4P", 0x0030_0500),
        ("CH32V003F4U", 0x0031_0500),
        ("CH32V003A4M", 0x0032_0500),
        ("CH32V003J4M", 0x0033_0500),
    ];
    parts.into_iter().find(|(part, _)| name.starts_with(part)).map(|(_, id)| id)
}

/// What RST_MODE makes of PD7: reference manual V1.9 table 16-4. The other
/// values than 11 differ in how long the pin is ignored during the power-on
/// reset.
pub fn nrst_mode(value: u32) -> NrstMode {
    if value == 0b11 { NrstMode::Gpio } else { NrstMode::Input }
}

/// The family file.
const FILE: &str = include_str!("../chips/v003/family.toml");

/// Every kind of peripheral in the series, by name.
const KINDS: &[(&str, &str)] = &[
    ("adc", include_str!("../chips/v003/adc.toml")),
    ("afio", include_str!("../chips/v003/afio.toml")),
    ("dm", include_str!("../chips/v003/dm.toml")),
    ("dma", include_str!("../chips/v003/dma.toml")),
    ("exten", include_str!("../chips/v003/exten.toml")),
    ("exti", include_str!("../chips/v003/exti.toml")),
    ("flash", include_str!("../chips/v003/flash.toml")),
    ("gpio", include_str!("../chips/v003/gpio.toml")),
    ("i2c", include_str!("../chips/v003/i2c.toml")),
    ("iwdg", include_str!("../chips/v003/iwdg.toml")),
    ("pwr", include_str!("../chips/v003/pwr.toml")),
    ("rcc", include_str!("../chips/v003/rcc.toml")),
    ("spi", include_str!("../chips/v003/spi.toml")),
    ("tim1", include_str!("../chips/v003/tim1.toml")),
    ("tim2", include_str!("../chips/v003/tim2.toml")),
    ("usart", include_str!("../chips/v003/usart.toml")),
    ("wwdg", include_str!("../chips/v003/wwdg.toml")),
];

/// The CH32V003, as its description files give it.
pub fn ch32v003() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/v003/ch32v003.toml"))?)
}
