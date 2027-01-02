//! The STM32U5 series, from its description files in `chips/u5`.
//!
//! The files cite their sources: the reference manual RM0456 and the
//! datasheet of each chip: DS14217 for the STM32U535xx, DS14216 for the
//! STM32U545xx, DS13737 for the STM32U575xx, DS13086 for the STM32U585xx,
//! DS13633 for the STM32U595xx and STM32U599xx, and DS13543 for the
//! STM32U5A5xx and STM32U5A9xx.
//!
//! The series has a Cortex-M33 core, so its chips are built as a
//! [`v8m::Mcu`](microsim_arm::v8m::Mcu).

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_desc::Chip;

use crate::clocks::{FlashLimits, apb_of};
use crate::memory_map::{MemoryMap, Unmodelled};
use crate::trustzone::aware;
use crate::{
    Constructor, Context, Description, Direction, Error, Family, Model, ModelledRegister,
    PeripheralDescription, Shared, adc, aes, backup_sram, comp, cordic, crc, crs, dac, dbg, dcache,
    dcmi, dlyb, dma, dma2d, exti, fdcan, flash, fmac, fsmc, gate, gfxmmu, gpio, gtzc, hash, hsi,
    i2c, icache, iwdg, lpgpio, lptim, ltdc, mdf, octospi, octospim, opamp, otfdec, otg, pka, pwr,
    ramcfg, rcc, reset, rng, rtc, saes, sai, sdmmc, signature, spi, syscfg, tamp, timer, usart,
    usb, vrefbuf, wwdg,
};

/// The family file.
const FAMILY: &str = include_str!("../chips/u5/family.toml");

/// Every kind of peripheral in the series, by name.
const KINDS: &[(&str, &str)] = &[
    ("adc", include_str!("../chips/u5/adc.toml")),
    ("adc4", include_str!("../chips/u5/adc4.toml")),
    ("adc_common", include_str!("../chips/u5/adc_common.toml")),
    ("adc_common_dual", include_str!("../chips/u5/adc_common_dual.toml")),
    ("adf", include_str!("../chips/u5/adf.toml")),
    ("aes", include_str!("../chips/u5/aes.toml")),
    ("comp", include_str!("../chips/u5/comp.toml")),
    ("cordic", include_str!("../chips/u5/cordic.toml")),
    ("crc", include_str!("../chips/u5/crc.toml")),
    ("crs", include_str!("../chips/u5/crs.toml")),
    ("dac", include_str!("../chips/u5/dac.toml")),
    ("dbgmcu", include_str!("../chips/u5/dbgmcu.toml")),
    ("dcache", include_str!("../chips/u5/dcache.toml")),
    ("dcache2", include_str!("../chips/u5/dcache2.toml")),
    ("dcmi", include_str!("../chips/u5/dcmi.toml")),
    ("dma2d", include_str!("../chips/u5/dma2d.toml")),
    ("dlyb", include_str!("../chips/u5/dlyb.toml")),
    ("dsi", include_str!("../chips/u5/dsi.toml")),
    ("exti", include_str!("../chips/u5/exti.toml")),
    ("fdcan", include_str!("../chips/u5/fdcan.toml")),
    ("flash", include_str!("../chips/u5/flash.toml")),
    ("fmac", include_str!("../chips/u5/fmac.toml")),
    ("gfxmmu", include_str!("../chips/u5/gfxmmu.toml")),
    ("gpdma", include_str!("../chips/u5/gpdma.toml")),
    ("gpio", include_str!("../chips/u5/gpio.toml")),
    ("gpu2d", include_str!("../chips/u5/gpu2d.toml")),
    ("gtzc1_mpcbb", include_str!("../chips/u5/gtzc1_mpcbb.toml")),
    ("gtzc1_tzic", include_str!("../chips/u5/gtzc1_tzic.toml")),
    ("gtzc1_tzsc", include_str!("../chips/u5/gtzc1_tzsc.toml")),
    ("gtzc2_mpcbb4", include_str!("../chips/u5/gtzc2_mpcbb4.toml")),
    ("gtzc2_tzic", include_str!("../chips/u5/gtzc2_tzic.toml")),
    ("gtzc2_tzsc", include_str!("../chips/u5/gtzc2_tzsc.toml")),
    ("hash", include_str!("../chips/u5/hash.toml")),
    ("hspi", include_str!("../chips/u5/hspi.toml")),
    ("i2c", include_str!("../chips/u5/i2c.toml")),
    ("icache", include_str!("../chips/u5/icache.toml")),
    ("iwdg", include_str!("../chips/u5/iwdg.toml")),
    ("lpdma", include_str!("../chips/u5/lpdma.toml")),
    ("lpgpio", include_str!("../chips/u5/lpgpio.toml")),
    ("lptim", include_str!("../chips/u5/lptim.toml")),
    ("lpuart", include_str!("../chips/u5/lpuart.toml")),
    ("ltdc", include_str!("../chips/u5/ltdc.toml")),
    ("fsmc", include_str!("../chips/u5/fsmc.toml")),
    ("mdf", include_str!("../chips/u5/mdf.toml")),
    ("octospim", include_str!("../chips/u5/octospim.toml")),
    ("otg_fs", include_str!("../chips/u5/otg_fs.toml")),
    ("otg_hs", include_str!("../chips/u5/otg_hs.toml")),
    ("ucpd", include_str!("../chips/u5/ucpd.toml")),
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
const STM32U575_FILE: &str = include_str!("../chips/u5/stm32u575.toml");
const STM32U585_FILE: &str = include_str!("../chips/u5/stm32u585.toml");
const STM32U595_FILE: &str = include_str!("../chips/u5/stm32u595.toml");
const STM32U599_FILE: &str = include_str!("../chips/u5/stm32u599.toml");
const STM32U5A5_FILE: &str = include_str!("../chips/u5/stm32u5a5.toml");
const STM32U5A9_FILE: &str = include_str!("../chips/u5/stm32u5a9.toml");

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

/// The STM32U575xx, as its description files give it.
pub fn stm32u575() -> Result<Chip, Error> {
    load(STM32U575_FILE)
}

/// The STM32U585xx, as its description files give it.
pub fn stm32u585() -> Result<Chip, Error> {
    load(STM32U585_FILE)
}

/// The STM32U595xx, as its description files give it.
pub fn stm32u595() -> Result<Chip, Error> {
    load(STM32U595_FILE)
}

/// The STM32U599xx, as its description files give it.
pub fn stm32u599() -> Result<Chip, Error> {
    load(STM32U599_FILE)
}

/// The STM32U5A5xx, as its description files give it.
pub fn stm32u5a5() -> Result<Chip, Error> {
    load(STM32U5A5_FILE)
}

/// The STM32U5A9xx, as its description files give it.
pub fn stm32u5a9() -> Result<Chip, Error> {
    load(STM32U5A9_FILE)
}

/// What [`extras`] gives.
type Extras = (&'static [ModelledRegister], &'static [(&'static str, Direction)]);

/// The model for a kind of peripheral of the series, if there is one.
pub(crate) fn model(kind: &str) -> Option<Model> {
    // The interrupts of EXTI lines without a model.
    let unraised: &[_] = match kind {
        "exti" => exti::u5::UNRAISED,
        _ => &[],
    };
    let (add, registers): (Constructor, _) = match kind {
        "adc" => (adc::adc1::add, adc::adc1::REGISTERS),
        "adc_common" => (adc::adc1::common_add, adc::adc1::COMMON_REGISTERS),
        "adc_common_dual" => (adc::adc1::common_add, adc::adc1::DUAL_REGISTERS),
        "adc4" => (adc::adc4::add, adc::adc4::REGISTERS),
        "comp" => (comp::add, comp::REGISTERS),
        "cordic" => (cordic::add, cordic::REGISTERS),
        "crc" => (crc::add, crc::REGISTERS),
        "crs" => (crs::add, crs::REGISTERS),
        "dac" => (dac::u5::add, dac::u5::REGISTERS),
        "dbgmcu" => (dbg::u5::add, dbg::u5::REGISTERS),
        "dcache" => (dcache::add, dcache::REGISTERS),
        "dcmi" => (dcmi::add, dcmi::REGISTERS),
        "dlyb" => (dlyb::add, dlyb::REGISTERS),
        "dma2d" => (dma2d::add, dma2d::REGISTERS),
        "exti" => (exti::u5::add, exti::u5::REGISTERS),
        "flash" => (flash::u5::add, flash::u5::REGISTERS),
        "gpdma" => (dma::u5::add, dma::u5::REGISTERS),
        "fdcan" => (fdcan::add, fdcan::REGISTERS),
        "fmac" => (fmac::add, fmac::REGISTERS),
        "fsmc" => (fsmc::add, fsmc::REGISTERS),
        "gfxmmu" => (gfxmmu::add, gfxmmu::REGISTERS),
        "gpio" => (gpio::add, gpio::REGISTERS),
        "gtzc1_mpcbb" => (gtzc::mpcbb::add, gtzc::mpcbb::REGISTERS_1),
        "gtzc1_tzic" => (gtzc::tzic::add, gtzc::tzic::REGISTERS_1),
        "gtzc1_tzsc" => (gtzc::tzsc::add, gtzc::tzsc::REGISTERS_1),
        "gtzc2_mpcbb4" => (gtzc::mpcbb::add, gtzc::mpcbb::REGISTERS_2),
        "gtzc2_tzic" => (gtzc::tzic::add, gtzc::tzic::REGISTERS_2),
        "gtzc2_tzsc" => (gtzc::tzsc::add, gtzc::tzsc::REGISTERS_2),
        "lpdma" => (dma::u5::add, dma::u5::LPDMA_REGISTERS),
        "lpgpio" => (lpgpio::add, lpgpio::REGISTERS),
        "ltdc" => (ltdc::add, ltdc::REGISTERS),
        "lptim" => (lptim::u5::add, lptim::u5::REGISTERS),
        "lpuart" => (usart::u5_add, usart::LPUART_REGISTERS),
        "usart" => (usart::u5_add, usart::REGISTERS),
        "aes" => (aes::add, aes::REGISTERS),
        "hash" => (hash::add, hash::REGISTERS),
        "i2c" => (i2c::u5_add, i2c::REGISTERS),
        "icache" => (icache::add, icache::REGISTERS),
        "iwdg" => (iwdg::u5::add, iwdg::REGISTERS),
        "hspi" => (octospi::hspi::add, octospi::REGISTERS),
        "octospi" => (octospi::add, octospi::REGISTERS),
        "octospim" => (octospim::add, octospim::REGISTERS),
        "adf" => (mdf::adf_add, mdf::ADF_REGISTERS),
        "mdf" => (mdf::mdf_add, mdf::MDF_REGISTERS),
        "sai" => (sai::add, sai::REGISTERS),
        "sdmmc" => (sdmmc::add, sdmmc::REGISTERS),
        "opamp" => (opamp::add, opamp::REGISTERS),
        "otfdec" => (otfdec::add, otfdec::REGISTERS),
        "pka" => (pka::add, pka::REGISTERS),
        "pssi" => (dcmi::pssi::add, dcmi::pssi::REGISTERS),
        "pwr" => (pwr::u5::add, pwr::u5::REGISTERS),
        "ramcfg" => (ramcfg::add, ramcfg::REGISTERS),
        "rcc" => (rcc::u5::add, rcc::u5::REGISTERS),
        "rng" => (rng::add, rng::REGISTERS),
        "rtc" => (RTC, rtc::u5::REGISTERS),
        "saes" => (saes::add, saes::REGISTERS),
        "spi" => (spi::u5::add, spi::u5::REGISTERS),
        "syscfg" => (syscfg::u5::add, syscfg::u5::REGISTERS),
        "tamp" => (tamp::u5::add, tamp::u5::REGISTERS),
        "tim1" => (TIM1, timer::u5::TIM1_REGISTERS),
        "tim15" => (TIM15, timer::u5::TIM15_REGISTERS),
        "tim16" => (TIM16, timer::u5::TIM16_REGISTERS),
        "tim2" => (TIM2, timer::u5::TIM2_REGISTERS),
        "tim6" => (TIM6, timer::G0_TIM6_REGISTERS),
        "otg_fs" => (otg::add, otg::REGISTERS),
        "otg_hs" => (otg::hs::add, otg::hs::REGISTERS),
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
        "comp" => (comp::SECOND_REGISTERS, comp::SIGNALS),
        "crs" => (&[], &[("SYNC", Direction::In)]),
        "dcmi" => (&[], dcmi::SIGNALS),
        "fdcan" => (&[], fdcan::SIGNALS),
        "flash" => (flash::u5::LARGE_REGISTERS, &[]),
        "fsmc" => (&[], fsmc::SIGNALS),
        "gpio" => (gpio::U5_REGISTERS, &[]),
        "gtzc1_mpcbb" => (gtzc::mpcbb::REGISTERS_3, &[]),
        "gtzc1_tzsc" => (gtzc::tzsc::WATERMARKS, &[]),
        // SMBA is SMBus's, which the model refuses.
        "i2c" => (i2c::U5_REGISTERS, &[("SCL", Direction::Both), ("SDA", Direction::Both)]),
        "iwdg" => (iwdg::u5::EXTRA_REGISTERS, &[]),
        "lpgpio" => (&[], lpgpio::SIGNALS),
        "lptim" => (&[], lptim::u5::SIGNALS),
        "ltdc" => (&[], ltdc::SIGNALS),
        "hspi" => (octospi::hspi::REGISTERS, octospi::hspi::SIGNALS),
        "octospi" => (&[], octospi::SIGNALS),
        "octospim" => (&[], octospim::SIGNALS),
        "adf" => (&[], mdf::ADF_SIGNALS),
        "mdf" => (mdf::FILTER_REGISTERS, mdf::MDF_SIGNALS),
        "opamp" => (opamp::SECOND_REGISTERS, &[]),
        "pssi" => (&[], dcmi::pssi::SIGNALS),
        "syscfg" => (syscfg::u5::PHY_REGISTERS, &[]),
        "sai" => (&[], sai::SIGNALS),
        "sdmmc" => (&[], sdmmc::SIGNALS),
        "pwr" => (pwr::u5::EXTRA_REGISTERS, &[]),
        "ramcfg" => (ramcfg::EXTRA_REGISTERS, &[]),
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
        "otg_fs" => (&[], otg::SIGNALS),
        "otg_hs" => (&[], otg::hs::SIGNALS),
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
    let is_u595 = chip.peripheral("ADC2").is_some();
    let caps = match description.name.as_str() {
        "TIM3" if is_u595 => &timer::u5::TIM3_U595,
        "TIM4" if is_u595 => &timer::u5::TIM4_U595,
        "TIM5" if is_u595 => &timer::u5::TIM5_U595,
        "TIM3" => &timer::u5::TIM3,
        "TIM4" => &timer::u5::TIM4,
        "TIM5" => &timer::u5::TIM5,
        _ if is_u595 => &timer::u5::TIM2_U595,
        _ if chip.peripheral("OTG_FS").is_some() => &timer::u5::TIM2_WITH_OTG_FS,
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
const RTC: Constructor = |description, chip, cx| rtc::add(&rtc::u5::LAYOUT, description, chip, cx);

/// TIM1 and TIM8, which share their kind, but not their triggers.
const TIM1: Constructor = |description, chip, cx| {
    let caps = match (description.name.as_str(), chip.peripheral("ADC2").is_some()) {
        ("TIM8", false) => &timer::u5::TIM8,
        ("TIM8", true) => &timer::u5::TIM8_U595,
        (_, false) => &timer::u5::TIM1,
        (_, true) => &timer::u5::TIM1_U595,
    };
    timer_add(caps, description, chip, cx);
};

impl MemoryMap {
    /// RM0456 rev 7 table 6 and figure 3.
    ///
    /// The core reaches SRAM1 and SRAM2 "through the system bus, or through the
    /// C-bus depending on the selected address" (section 2.3.3). Bit 28 of an
    /// address selects its secure alias. No document says what that does while
    /// TrustZone is off, so it is a fault.
    // TODO: find out what the secure aliases do with TZEN = 0 on hardware.
    const U5: MemoryMap = MemoryMap {
        sram_alias: Some(0x0A00_0000),
        unmodelled: &[
            // Table 51.
            Unmodelled {
                name: "system memory",
                ranges: &[(0x0BF9_0000, 0x0BF9_7FFF)],
                what: "the bootloader in the system memory",
            },
        ],
        trustzone: [
            &[Unmodelled {
                name: "secure alias",
                ranges: &[
                    (0x0C00_0000, 0x0FFF_FFFF),
                    (0x3000_0000, 0x3FFF_FFFF),
                    (0x5000_0000, 0x5FFF_FFFF),
                ],
                what: "an address for secure code, with TrustZone off",
            }],
            // Table 51.
            &[Unmodelled {
                name: "RSS",
                ranges: &[(0x0FF8_0000, 0x0FF8_7FFF)],
                what: "the root security services (RSS)",
            }],
        ],
    };
}

impl Family {
    pub const U5: Family = Family {
        name: "STM32U5",
        model,
        flash_limits: FlashLimits::U5,
        // DS14216 rev 5 table 27.
        lse_signals: ["OSC32_IN", "OSC32_OUT"],
        hse_signals: &[["OSC_IN", "OSC_OUT"]],
        // RM0456 rev 7 section 7.9.13.
        watchdog_option: "IWDG_SW",
        modelled_options: &[
            "RDP",
            "WRP1A_UNLOCK",
            "WRP1A_PSTRT",
            "WRP1A_PEND",
            "WRP1B_UNLOCK",
            "WRP1B_PSTRT",
            "WRP1B_PEND",
            "WRP2A_UNLOCK",
            "WRP2A_PSTRT",
            "WRP2A_PEND",
            "WRP2B_UNLOCK",
            "WRP2B_PSTRT",
            "WRP2B_PEND",
            "SRAM2_ECC",
            "SRAM3_ECC",
            "BKPRAM_ECC",
            "TZEN",
            "SECBOOTADD0",
            "BOOT_LOCK",
            "SECWM1_PSTRT",
            "SECWM1_PEND",
            "HDP1EN",
            "HDP1_PEND",
            "SECWM2_PSTRT",
            "SECWM2_PEND",
            "HDP2EN",
            "HDP2_PEND",
        ],
        // DS14216 rev 5 table 82.
        hsi: hsi::Symbols { hz: 16_000_000, frequency: "fHSI16", start_up: "tsu(HSI16)" },
        // RM0456 rev 7 section 11.4: "The MSIS is used as system clock source
        // after startup from reset, configured at 4 MHz."
        msi: Some("fMSI"),
        // DS14216 rev 5 table 86.
        lsi_start_up: "tSU(LSI)",
        // RM0456 rev 7 section 7.9.13 has no such option: NRST is a pin of its
        // own.
        nrst_option: "NRST_MODE",
        nrst_mode: |_| Err("the STM32U5 has no option NRST_MODE".into()),
        // DS14216 rev 5 table 102.
        nrst_pulse: Some("tNF(NRST)"),
        // RM0456 rev 7 section 11.3 gives no wait after tRSTTEMPO.
        reset: reset::Traits { load_cycles: 0, ..reset::Traits::STM32 },
        remaps: &[],
        strengths: syscfg::u5::STRENGTHS,
        stops: Some(pwr::u5::stop::stops),
        freezes: gate::freezes,
        // RM0456 rev 7 section 13.3.2.
        lsco_over_port: true,
        rtc_domain_output: Some("power_switch"),
        factory: &[],
        calibration: signature::u5,
        unique_id: Some(signature::U5),
        memory_map: MemoryMap::U5,
        memories_add: |chip, cx| {
            cx.shared.u5.line = Line::of(chip);
            backup_sram::add(chip, cx);
            ramcfg::ecc::add(chip, cx);
        },
        options_check: flash::u5::options_check,
        temperature_sensor: true,
    };
}

/// What only the models of the series share, in [`Shared::u5`](crate::Shared::u5).
#[doc(hidden)]
#[derive(Clone, Debug)]
pub struct State {
    /// The line of the chip.
    pub(crate) line: Line,
    /// The clocks that the U5's LPTIMs count.
    pub counted: rcc::u5::kernels::Counted,
    /// The sampling phases of ADC1 and ADC2, which tell ADC4.
    pub adc_samplings: [adc::u5::Samplings; 2],
    /// How often a Stop mode switched off the SRAMs of the peripherals of the
    /// U5, by PWR_CR2's PRAMPDS.
    pub pram_losses: u32,
    /// How often a Stop mode switched off the RAM of the U5's PKA, by PWR_CR2's
    /// PKARAMPDS.
    pub pka_ram_losses: u32,
    /// The same of the CLUTs of the DMA2D, by DMA2DRAMPDS.
    pub dma2d_ram_losses: u32,
    /// The same of the look-up table of the GFXMMU, by GPRAMPDS.
    pub gfxmmu_ram_losses: u32,
    /// The same of the CLUTs of the LTDC, by GPRAMPDS, or Stop 2 or Stop 3.
    pub ltdc_ram_losses: u32,
    /// The banks of the U5's FSMC that have the erratum of bursts of bytes, as
    /// their memory is a PSRAM: the GPDMA reports it.
    pub fsmc_drops_byte_bursts: [bool; 4],
    /// The U5's RNG gives numbers, as it last had its clock.
    pub rng_has_numbers: bool,
    /// RCC_AHB1ENR's BKPSRAMEN on the U5: the backup SRAM has its clock.
    pub backup_sram_clocked: bool,
    /// Whether the TAMP of the U5 takes a failure of the LSE as a tamper.
    pub lse_tamper: bool,
    /// What the OCTOSPIM and the OCTOSPIs tell each other, on a chip that has
    /// it.
    pub octospim: Option<Box<octospim::State>>,
    /// What the delay blocks of the U5 and their peripherals tell each other.
    pub delay_blocks: dlyb::Links,
    /// TRIM of CRS_CR, by which RCC trims the HSI48, on a chip with a CRS: see
    /// [`crs`].
    pub hsi48_trim: u32,
    /// The HSI16 is SYSCLK as the chip wakes from Stop mode, and not MSIS, on a
    /// chip that has both: RCC tells PWR.
    pub wakes_on_hsi16: bool,
    /// From when the clock that the chip wakes on runs in Stop mode, as while a
    /// peripheral asks for the bus clocks: RCC tells PWR.
    pub sysclk_in_stop: Option<Time>,
    /// What DCACHE1 holds of the memory behind the OCTOSPI: see [`dcache`].
    pub dcache: dcache::Lines,
    /// The clocks that the two SAIs of a chip have for each other: see [`sai`].
    pub sais: [sai::External; 2],
    /// What the DCMI and the PSSI tell each other: see [`dcmi`].
    pub camera: dcmi::Camera,
    /// What OTFDEC1 and OTFDEC2 decrypt of that memory: see [`otfdec`].
    pub otfdecs: [otfdec::Regions; 2],
    /// The key that the U5's SAES shares with its AES: see [`saes`].
    pub saes: saes::Sharing,
    /// What PWR and RCC tell each other of the booster, on a chip that has one.
    pub booster: pwr::u5::Booster,
    /// The supply of the OTG_HS, as PWR has it.
    pub usb_supply: pwr::u5::usb::UsbSupply,
    /// SYSCFG_OTGHSPHYCR, which sets up the PHY of the OTG_HS.
    pub otg_hs_phy: u32,
    /// Whether SRAM1 and SRAM2 both have a wait state, on a chip with RAMCFG.
    pub srams_wait: bool,
    /// What keeps the U5's SRAMs from being reached, and their ECC: what
    /// RAMCFG, TAMP and the memories tell each other.
    pub srams: ramcfg::access::State,
    /// Who reaches the peripherals and the memories: see [`gtzc`].
    pub gtzc: gtzc::State,
    /// What RCC, PWR, SYSCFG, EXTI and the GPIO ports have as secure and
    /// privileged.
    pub aware: aware::State,
}

/// A line of the series: the chips that share an errata sheet, and whose
/// datasheets have the same electrical characteristics.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) enum Line {
    /// The STM32U535 and STM32U545: ES0587 rev 6, DS14217 rev 5 and DS14216 rev
    /// 5.
    #[default]
    U545,
    /// The STM32U575 and STM32U585: ES0499 rev 12, DS13737 rev 10 and DS13086
    /// rev 10.
    U585,
    /// The STM32U595 and STM32U5A5: ES0553 rev 6, DS13633 rev 3 and DS13543 rev
    /// 3.
    U595,
}

impl Line {
    /// That of `chip`.
    pub fn of(chip: &Description) -> Line {
        if chip.sram5.is_some() {
            Line::U595
        } else if chip.peripheral("OCTOSPIM").is_some() {
            Line::U585
        } else {
            Line::U545
        }
    }
}

/// The line of the chip.
pub(crate) fn line(cx: &BusCx) -> Line {
    cx.shared::<Shared>().u5.line
}

impl Context<'_, '_> {
    /// Whether the chip is of one of the silicon revisions `names` of `line`.
    pub(crate) fn is_revision_of(&self, line: Line, names: &[&str]) -> bool {
        self.shared.u5.line == line && self.is_revision(names)
    }
}

impl State {
    /// As after a power-on reset.
    pub(crate) fn new() -> State {
        State {
            line: Line::default(),
            wakes_on_hsi16: false,
            sysclk_in_stop: None,
            counted: rcc::u5::kernels::Counted::default(),
            adc_samplings: Default::default(),
            pram_losses: 0,
            pka_ram_losses: 0,
            dma2d_ram_losses: 0,
            gfxmmu_ram_losses: 0,
            ltdc_ram_losses: 0,
            fsmc_drops_byte_bursts: [false; 4],
            rng_has_numbers: false,
            backup_sram_clocked: true,
            lse_tamper: false,
            octospim: None,
            delay_blocks: dlyb::Links::default(),
            dcache: dcache::Lines::default(),
            sais: Default::default(),
            camera: dcmi::Camera::default(),
            otfdecs: Default::default(),
            saes: saes::Sharing::default(),
            booster: pwr::u5::Booster::default(),
            usb_supply: pwr::u5::usb::UsbSupply::default(),
            otg_hs_phy: 0,
            srams_wait: false,
            srams: ramcfg::access::State::default(),
            gtzc: gtzc::State::default(),
            aware: aware::State::default(),
            hsi48_trim: crs::HSI48_TRIM_RESET,
        }
    }
}
