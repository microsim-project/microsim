//! The PY32F0 series, from its description files in `chips/f0`.
//!
//! The files cite their sources: the PY32F030 Reference Manual V1.6, the
//! PY32F030 Datasheet V1.8, the PY32F003 Reference Manual V1.5 and the PY32F003
//! Datasheet V1.9, the PY32F002A Reference Manual V1.4, the PY32F002A
//! Datasheet V0.2, the PY32F002B Reference Manual V1.0, the PY32F002B Datasheet
//! V1.8, the PY32F002B-C Reference Manual V1.0 and the PY32F002B-C Datasheet
//! V1.1, the PY32F040 Reference Manual V0.2 and the PY32F040 Datasheet V1.1,
//! the PY32F040-E Reference Manual V0.2 and the PY32F040-E Datasheet V1.2, the
//! PY32F07X Reference Manual V0.2, the PY32F071 Datasheet V0.8 and the
//! PY32F072 Datasheet V1.3, the PY32F07X-E Reference Manual V0.2, the
//! PY32F071-E Datasheet V1.4 and the PY32F072-E Datasheet V1.2, the PY32F031
//! Reference Manual V0.6 and the PY32F031 Datasheet V1.1, the PY32L020
//! Reference Manual V1.3 and the PY32L020 Datasheet V2.0, the PY32F032
//! Reference Manual (Chinese) V0.3 and the PY32F032 Datasheet V0.11, the
//! PY32F021 Reference Manual (Chinese) V0.5 and the PY32F021 Datasheet
//! (Chinese) V0.5, and the PY32L090 Reference Manual (Chinese) V0.2, the
//! PY32L090 Datasheet V1.4 and the PY32T090 Reference Manual V0.3.

use microsim_desc::Chip;
use microsim_stm32::clocks::FlashLimits;
use microsim_stm32::hsi::Symbols;
use microsim_stm32::memory_map::MemoryMap;
use microsim_stm32::reset::{NrstMode, Traits};
use microsim_stm32::signature::UniqueId;
use microsim_stm32::{Constructor, Direction, Error, Family, Model, ModelledRegister};

use crate::timer::{f032, f040, l090};
use crate::{
    adc, can, comp, cordic, crc, ctc, dac, dbg, div, dma, exti, f002a, f002b, f002b_c, flash, gpio,
    i2c, iwdg, lcd, led, lptim, lpuart, opa, pwm, pwr, rcc, rtc, spi, syscfg, tamp, timer, uart,
    usart, usb, vrefbuf, wwdg,
};

/// The PY32F030's family.
pub const FAMILY: Family = Family {
    name: "PY32F0",
    model,
    // Reference manual V1.6 section 4.8.1: LATENCY 0 is for a system clock of
    // "24 MHz and below", and 1 for one "at 48 MHz".
    flash_limits: FlashLimits::new(&[&[24_000_000, 48_000_000]]),
    // Datasheet V1.8 table 3-2: PA10 and PA9 for the LSE, PF0 and PF1 for the
    // HSE.
    lse_signals: ["OSC32_IN", "OSC32_OUT"],
    hse_signals: &[["OSC_IN", "OSC_OUT"]],
    // Reference manual V1.6 section 4.8.6.
    watchdog_option: "IWDG_SW",
    modelled_options: &["BOR_EN", "BOR_LEV", "RDP"],
    // Datasheet V1.8 table 5-15.
    hsi: Symbols { hz: 8_000_000, frequency: "fHSI", start_up: "tStab(HSI)" },
    msi: None,
    // Datasheet V1.8 table 5-16.
    lsi_start_up: "tStab(LSI)",
    nrst_option: "NRST_MODE",
    nrst_mode,
    nrst_pulse: Some("VNF(NRST)"),
    // Reference manual V1.6 section 7.1.3: "the reset generated inside the
    // chip is not output on the NRST pin". No document gives a wait after
    // tRSTTEMPO.
    // TODO: whether a chip whose NRST_MODE is GPIO sees the pin before the
    // option bytes are loaded.
    reset: Traits { load_cycles: 0, shows_power_on: false, has_brown_out: true, other: None },
    remaps: &[],
    strengths: led::STRENGTHS,
    stops: Some(pwr::stops),
    freezes: pwr::freezes,
    lsco_over_port: false,
    rtc_domain_output: None,
    factory: &FACTORY,
    calibration: adc::calibration,
    unique_id: Some(UNIQUE_ID),
    memory_map: MemoryMap::PLAIN,
    memories_add: |_, _| {},
    options_check: |_, _| Ok(()),
    temperature_sensor: true,
};

/// Reference manual V1.6 section 4.3: the lot's number in ASCII in bytes 0 to 3
/// and 5 to 7, the wafer's in byte 4, Y and X on the wafer in bytes 9 to 11,
/// and 0x78 in byte 12. The others are "internal coding", which is 0 here. The
/// lot is made up.
///
/// The PY32F003's Reference Manual V1.5 and the PY32F002A's V1.4 have the same
/// in their sections 4.3.
// TODO: check on hardware what is behind the 16 bytes. Section 4.1 gives the
// unique ID 128 bytes, up to 0x1FFF_0E7F, and does not say what the others
// hold. AN1065 has VREFINT at 0x1FFF_0E20.
const UNIQUE_ID: UniqueId =
    UniqueId { address: 0x1FFF_0E00, default: b"SIM0\x01000\x00\x01\x01\x00\x78\x00\x00\x00" };

/// The PY32F003's family, which differs in its limits.
pub const F003_FAMILY: Family = Family {
    // PY32F003 Datasheet V1.9 table 5-4: fHCLK is 32 MHz at most. PY32F003
    // Reference Manual V1.5 section 4.8.1 has LATENCY 0 for "24 MHz and below".
    flash_limits: FlashLimits::new(&[&[24_000_000, 32_000_000]]),
    ..FAMILY
};

/// The PY32F002A's family.
pub const F002A_FAMILY: Family = Family {
    // PY32F002A Datasheet V0.2 table 5-4: fHCLK is 24 MHz at most. PY32F002A
    // Reference Manual V1.4 section 4.8.1 still has LATENCY.
    flash_limits: FlashLimits::new(&[&[24_000_000, 24_000_000]]),
    factory: &F002A_FACTORY,
    ..F003_FAMILY
};

/// The PY32F002B's family.
pub const F002B_FAMILY: Family = Family {
    // PY32F002B Datasheet V1.8 table 5-14. It has no other setting.
    hsi: Symbols { hz: 24_000_000, frequency: "fHSI", start_up: "tStab(HSI)" },
    // PY32F002B Datasheet V1.8 table 5-4: fHCLK is 24 MHz at most.
    flash_limits: FlashLimits::new(&[&[24_000_000, 24_000_000]]),
    // PY32F002B Datasheet V1.8 table 3-2: PC1 and PB7 for the LSE, and PA6 for
    // the clock that is the HSE. No pin has the second signal, as the HSE takes
    // no crystal.
    lse_signals: ["OSC32IN", "OSC32OUT"],
    hse_signals: &[["EXTERNAL_CLOCK_IN", ""]],
    // PY32F002B Reference Manual V1.0 sections 4.8.6 and 4.8.8. SWD_MODE has a
    // meaning with NRST_MODE at 1 alone, and GPIO sees to it.
    modelled_options: &["SWD_MODE", "BOR_EN", "BOR_LEV", "NBOOT1", "BOOT0", "BOOT_SIZE"],
    strengths: &[],
    factory: &F002B_FACTORY,
    calibration: adc::calibration_f002b,
    // PY32F002B Reference Manual V1.0 section 4.3 has it laid out as the
    // PY32F030's.
    unique_id: Some(UniqueId { address: 0x1FFF_0000, ..UNIQUE_ID }),
    ..FAMILY
};

/// The PY32F002B-C's family.
pub const F002B_C_FAMILY: Family = Family {
    // PY32F002B-C Datasheet V1.1 table 5-4: fHCLK is 48 MHz at most.
    // PY32F002B-C Reference Manual V1.0 section 4.8.1 has LATENCY without a
    // frequency, so the limit is the PY32F030's.
    // TODO: check on hardware.
    flash_limits: FlashLimits::new(&[&[24_000_000, 48_000_000]]),
    // PY32F002B-C Reference Manual V1.0 sections 4.8.6 and 4.8.8.
    modelled_options: &[
        "IWDG_STOP",
        "SWD_MODE",
        "BOR_EN",
        "BOR_LEV",
        "NBOOT1",
        "BOOT0",
        "BOOT_SIZE",
    ],
    factory: &F002B_C_FACTORY,
    calibration: adc::calibration_f002b_c,
    // Section 4.3 of that manual has no layout of the unique ID, so this one
    // has the PY32F002B's.
    ..F002B_FAMILY
};

/// The PY32L020's family. PY32L020 Reference Manual V1.3 has the PY32F002B-C's
/// option bytes in its sections 4.8.6 and 4.8.8, and gives the limit of 24 MHz
/// for LATENCY 0 in its section 4.8.1. fHCLK is 48 MHz at most: PY32L020
/// Datasheet V2.0 table 5-4.
pub const L020_FAMILY: Family = Family { factory: &L020_FACTORY, ..F002B_C_FAMILY };

/// The PY32F040's family, and that of the PY32F071 and PY32F072. PY32F07X
/// Reference Manual V0.2 has the same in its sections 4.2.1, 4.7.1 and 4.7.6.
pub const F040_FAMILY: Family = Family {
    // PY32F040 Reference Manual V0.2 section 4.7.1: LATENCY 0 is for a system
    // clock of up to 24 MHz, 1 for up to 48 MHz and 2 for up to 72 MHz.
    flash_limits: FlashLimits::new(&[&[24_000_000, 48_000_000, 72_000_000]]),
    modelled_options: &["IWDG_STOP", "BOR_EN", "BOR_LEV", "RDP"],
    strengths: &[],
    factory: &F040_FACTORY,
    calibration: adc::f040::calibration,
    // PY32F040 Reference Manual V0.2 section 4.2.1 has it in the 256 bytes from
    // 0x1FFF_3000, and gives no layout.
    unique_id: None,
    ..FAMILY
};

/// The PY32F040-E's family, and that of the PY32F071-E and PY32F072-E.
/// PY32F040-E Reference Manual V0.2 has the same wait states in its section
/// 4.7.1, and the same bits for the options in its sections 4.7.6 and 4.7.7,
/// and so has the PY32F07X-E's V0.2.
pub const F040_E_FAMILY: Family =
    Family { calibration: adc::f040::f040_e_calibration, ..F040_FAMILY };

/// The PY32F031's family.
pub const F031_FAMILY: Family = Family {
    // PY32F031 Reference Manual V0.6 section 4.8.1: LATENCY 0 is for a system
    // clock of up to 24 MHz, 1 for up to 48 MHz and 2 for up to 72 MHz.
    flash_limits: FlashLimits::new(&[&[24_000_000, 48_000_000, 72_000_000]]),
    // Sections 4.8.6 and 7.1.2 of the same.
    modelled_options: &["IWDG_STOP", "BOR_EN", "BOR_LEV", "RDP"],
    strengths: syscfg::f040::F031_STRENGTHS,
    factory: &F031_FACTORY,
    // Section 4.3 of the same has the PY32F030's layout of the unique ID.
    ..FAMILY
};

/// The PY32F021's family. Its options, the latencies, the strengths and the
/// factory's words are the PY32F031's: PY32F021 Reference Manual (Chinese) V0.5
/// sections 4.4.1, 4.4.2, 4.8.1 and 10.1.7.
pub const F021_FAMILY: Family = F031_FAMILY;

/// The PY32F032's family.
pub const F032_FAMILY: Family = Family {
    // PY32F032 Reference Manual (Chinese) V0.3 section 4.7.1: LATENCY 0 is for
    // a system clock of up to 24 MHz, 1 for up to 48 MHz and 2 for up to 72
    // MHz, and 3 is "not needed at 72 MHz".
    flash_limits: FlashLimits::new(&[&[24_000_000, 48_000_000, 72_000_000, 72_000_000]]),
    // Sections 4.7.6 and 9.3.1 of the same.
    modelled_options: &["IWDG_STOP", "SWD_MODE", "BOR_EN", "BOR_LEV", "BOOT_LOCK", "NBOOT1", "RDP"],
    strengths: syscfg::f040::F032_STRENGTHS,
    factory: &F032_FACTORY,
    calibration: adc::f032::calibration,
    // Section 4.2.1 has it in the 128 bytes from 0x1FFF_0F00, and gives no
    // layout. The model takes the PY32F030's.
    // TODO: check on hardware.
    unique_id: Some(UniqueId { address: 0x1FFF_0F00, ..UNIQUE_ID }),
    ..FAMILY
};

/// The PY32L090's family.
pub const L090_FAMILY: Family = Family {
    // PY32L090 Reference Manual (Chinese) V0.2 section 4.9.1: LATENCY 0 is for
    // a system clock of up to 24 MHz, 1 for up to 48 MHz and 2 for up to 72
    // MHz. Section 5.4.1: range 2, PWR_CR1's MR_VSEL at 10, is for up to 8 MHz.
    flash_limits: FlashLimits::new(&[
        &[24_000_000, 48_000_000, 72_000_000],
        &[rcc::l090::LOW_VOLTAGE_HZ],
    ]),
    // Section 4.9.7 of the same, and PY32T090 Reference Manual V0.3 section
    // 4.9.7.
    modelled_options: &["IWDG_STOP", "SWD_MODE", "BOR_EN", "BOR_LEV", "BOOT_LOCK", "NBOOT1", "RDP"],
    strengths: syscfg::l090::STRENGTHS,
    factory: &L090_FACTORY,
    calibration: adc::l090::calibration,
    // PA6 to PA8 are in the backup domain: sections 5.4.7 and 27.3.3.
    rtc_domain_output: Some("backup"),
    // Section 4.2.1 has it in the 256 bytes from 0x1FFF_1C00, and gives no
    // layout. The model takes the PY32F030's.
    // TODO: check on hardware.
    unique_id: Some(UniqueId { address: 0x1FFF_1C00, ..UNIQUE_ID }),
    ..FAMILY
};

/// The factory configuration bytes of the PY32F031 that have a model:
/// [`rcc::F031_FACTORY`], [`flash::F031_FACTORY`] and [`adc::FACTORY`].
const F031_FACTORY: [(u32, u32); 34] = {
    let mut words = [(0, 0); 34];
    let mut index = 0;
    while index < words.len() {
        words[index] = match index {
            0..6 => rcc::F031_FACTORY[index],
            6..31 => flash::F031_FACTORY[index - 6],
            _ => adc::FACTORY[index - 31],
        };
        index += 1;
    }
    words
};

/// The factory configuration bytes of the PY32F032 that have a model:
/// [`rcc::F032_FACTORY`] and [`adc::f032::FACTORY`].
const F032_FACTORY: [(u32, u32); 13] = {
    let mut words = [(0, 0); 13];
    let mut index = 0;
    while index < words.len() {
        words[index] = match index {
            0..7 => rcc::F032_FACTORY[index],
            _ => adc::f032::FACTORY[index - 7],
        };
        index += 1;
    }
    words
};

/// The factory configuration bytes of the PY32L090 that have a model:
/// [`rcc::l090::FACTORY`] and [`adc::l090::FACTORY`].
const L090_FACTORY: [(u32, u32); rcc::l090::FACTORY.len() + 2] = {
    let mut words = [(0, 0); rcc::l090::FACTORY.len() + 2];
    let mut index = 0;
    while index < words.len() {
        let clocks = rcc::l090::FACTORY.len();
        words[index] = if index < clocks {
            rcc::l090::FACTORY[index]
        } else {
            adc::l090::FACTORY[index - clocks]
        };
        index += 1;
    }
    words
};

/// The factory configuration bytes of the PY32F040 that have a model:
/// [`rcc::F040_FACTORY`], [`flash::F040_FACTORY`] and [`adc::f040::FACTORY`].
const F040_FACTORY: [(u32, u32); 34] = {
    let mut words = [(0, 0); 34];
    let mut index = 0;
    while index < words.len() {
        words[index] = match index {
            0..6 => rcc::F040_FACTORY[index],
            6..31 => flash::F040_FACTORY[index - 6],
            _ => adc::f040::FACTORY[index - 31],
        };
        index += 1;
    }
    words
};

/// The factory configuration bytes of the PY32F002B-C that have a model:
/// [`rcc::F002B_C_FACTORY`], [`flash::F002B_C_FACTORY`] and
/// [`adc::F002B_C_FACTORY`].
const F002B_C_FACTORY: [(u32, u32); 31] = {
    let mut words = [(0, 0); 31];
    let mut index = 0;
    while index < words.len() {
        words[index] = match index {
            0..5 => rcc::F002B_C_FACTORY[index],
            5..25 => flash::F002B_C_FACTORY[index - 5],
            _ => adc::F002B_C_FACTORY[index - 25],
        };
        index += 1;
    }
    words
};

/// The same of the PY32L020: [`rcc::L020_FACTORY`], [`flash::L020_FACTORY`] and
/// [`adc::F002B_C_FACTORY`].
const L020_FACTORY: [(u32, u32); 19] = {
    let mut words = [(0, 0); 19];
    let mut index = 0;
    while index < words.len() {
        words[index] = match index {
            0..3 => rcc::L020_FACTORY[index],
            3..13 => flash::L020_FACTORY[index - 3],
            _ => adc::F002B_C_FACTORY[index - 13],
        };
        index += 1;
    }
    words
};

/// The factory configuration bytes of the PY32F002B that have a model.
const F002B_FACTORY: [(u32, u32); 11] = {
    let ([hsi, lsi], [one, two, three, four, five]) = (rcc::F002B_FACTORY, flash::F002B_FACTORY);
    let [vrefint, vref15, vref20, vref25] = adc::F002B_FACTORY;
    [vrefint, vref15, vref20, vref25, hsi, one, two, three, four, five, lsi]
};

/// The factory configuration bytes of the PY32F002A that have a model:
/// PY32F002A Reference Manual V1.4 table 4-6 has those of the flash and the HSI
/// for 8 MHz and 24 MHz, and section 8.6.2 the LSI's.
const F002A_FACTORY: [(u32, u32); 16] = {
    let mut words = [(0, 0); 16];
    let mut index = 0;
    while index < words.len() {
        words[index] = match index {
            0 => rcc::FACTORY[1],
            1 => rcc::FACTORY[4],
            2..7 => flash::FACTORY[index - 2 + 5],
            7..12 => flash::FACTORY[index - 7 + 20],
            12..15 => adc::FACTORY[index - 12],
            _ => rcc::LSI_FACTORY,
        };
        index += 1;
    }
    words
};

/// The factory configuration bytes that have a model: [`rcc::FACTORY`],
/// [`flash::FACTORY`], [`adc::FACTORY`] and [`rcc::LSI_FACTORY`].
const FACTORY: [(u32, u32); 34] = {
    let mut words = [(0, 0); 34];
    let mut index = 0;
    while index < words.len() {
        words[index] = match index {
            0..5 => rcc::FACTORY[index],
            5..30 => flash::FACTORY[index - 5],
            30..33 => adc::FACTORY[index - 30],
            _ => rcc::LSI_FACTORY,
        };
        index += 1;
    }
    words
};

/// What adds a model, its registers and its signals.
type Parts = (Constructor, &'static [ModelledRegister], &'static [(&'static str, Direction)]);

/// The model for a kind of peripheral of the series, if there is one.
fn model(kind: &str) -> Option<Model> {
    let (add, registers, signals): Parts = match kind {
        "adc" => (adc::add, adc::REGISTERS, &[]),
        "adc_f002a" => (f002a::adc_add, adc::REGISTERS, &[]),
        "adc_f002b" => (f002b::adc_add, adc::REGISTERS, &[]),
        "adc_f002b_c" => (f002b_c::adc_add, adc::REGISTERS, &[]),
        "can" => (can::add, can::REGISTERS, can::SIGNALS),
        "comp" => (comp::add, comp::REGISTERS, comp::SIGNALS),
        "comp_f002b" => (comp::f002b_add, comp::REGISTERS, comp::SIGNALS),
        "comp_f002b_c" => (comp::f002b_c_add, comp::REGISTERS, comp::SIGNALS),
        "crc" => (crc::add, crc::REGISTERS, &[]),
        "dbg" => (dbg::add, microsim_stm32::dbg::REGISTERS, &[]),
        "dbg_f002a" => (f002a::dbg_add, microsim_stm32::dbg::REGISTERS, &[]),
        "dbg_f002b" => (f002b::dbg_add, microsim_stm32::dbg::REGISTERS, &[]),
        "dbg_f002b_c" => (f002b_c::dbg_add, microsim_stm32::dbg::REGISTERS, &[]),
        "dma" => (dma::add, dma::REGISTERS, &[]),
        "exti" => (exti::add, exti::REGISTERS, &[]),
        "exti_f002a" => (f002a::exti_add, exti::REGISTERS, &[]),
        "exti_f002b" => (f002b::exti_add, exti::F002B_REGISTERS, &[]),
        "flash" => (flash::add, flash::REGISTERS, &[]),
        "flash_f002b" => (f002b::flash_add, flash::F002B_REGISTERS, &[]),
        "flash_f002b_c" => (f002b_c::flash_add, flash::F002B_REGISTERS, &[]),
        "gpio" => (gpio::add, microsim_stm32::gpio::REGISTERS, &[]),
        "gpio_f002b" => (f002b::gpio_add, microsim_stm32::gpio::REGISTERS, &[]),
        "i2c" => (i2c::add, i2c::REGISTERS, i2c::SIGNALS),
        "i2c_f002a" => (f002a::i2c_add, i2c::REGISTERS, i2c::SIGNALS),
        "i2c_f002b" => (f002b::i2c_add, i2c::REGISTERS, i2c::SIGNALS),
        "iwdg" => (iwdg::add, iwdg::REGISTERS, &[]),
        "led" => (led::add, led::REGISTERS, led::SIGNALS),
        "lptim" => (lptim::add, lptim::REGISTERS, &[]),
        "lptim_f002b" => (lptim::f002b_add, lptim::REGISTERS, &[]),
        "lptim_f002b_c" => (lptim::f002b_c_add, lptim::REGISTERS, &[]),
        "pwr" => (pwr::add, pwr::REGISTERS, &[]),
        "pwr_f002a" => (f002a::pwr_add, f002a::PWR_REGISTERS, &[]),
        "pwr_f002b" => (f002b::pwr_add, pwr::F002B_REGISTERS, &[]),
        "pwr_f002b_c" => (f002b_c::pwr_add, pwr::F002B_C_REGISTERS, &[]),
        "rcc" => (rcc::add, rcc::REGISTERS, rcc::SIGNALS),
        "rcc_f002a" => (rcc::f002a_add, rcc::F003_REGISTERS, rcc::SIGNALS),
        "rcc_f002b" => (rcc::f002b_add, rcc::F003_REGISTERS, rcc::SIGNALS),
        "rcc_f002b_c" => (rcc::f002b_c_add, rcc::F003_REGISTERS, rcc::SIGNALS),
        "rcc_f003" => (rcc::f003_add, rcc::F003_REGISTERS, rcc::SIGNALS),
        "rtc" => (rtc::add, rtc::REGISTERS, rtc::SIGNALS),
        "spi" => (spi::add, spi::REGISTERS, spi::SIGNALS),
        "spi_f002a" => (f002a::spi_add, spi::REGISTERS, spi::SIGNALS),
        "spi_f002b" => (f002b::spi_add, spi::REGISTERS, spi::SIGNALS),
        "spi_f002b_c" => (f002b_c::spi_add, spi::REGISTERS, spi::SIGNALS),
        "syscfg" => (syscfg::add, syscfg::REGISTERS, &[]),
        "syscfg_f002a" => (f002a::syscfg_add, f002a::SYSCFG_REGISTERS, &[]),
        "syscfg_f002b" => (f002b::syscfg_add, syscfg::F002B_REGISTERS, &[]),
        "syscfg_f002b_c" => (f002b_c::syscfg_add, syscfg::F002B_REGISTERS, &[]),
        "tim1" => (timer::tim1_add, timer::TIM1_REGISTERS, timer::TIM1_SIGNALS),
        "tim1_f002a" => (f002a::tim1_add, f002a::TIM1_REGISTERS, timer::TIM1_SIGNALS),
        "tim1_f002b" => (f002b::tim1_add, f002a::TIM1_REGISTERS, timer::TIM1_SIGNALS),
        "tim1_f002b_c" => (f002b_c::tim1_add, f002a::TIM1_REGISTERS, timer::TIM1_SIGNALS),
        "tim3" => (timer::tim3_add, timer::TIM3_REGISTERS, timer::TIM3_SIGNALS),
        "tim14" => (timer::tim14_add, timer::TIM14_REGISTERS, timer::TIM14_SIGNALS),
        "tim14_f002b" => (f002b::tim14_add, timer::TIM14_REGISTERS, timer::TIM14_SIGNALS),
        "tim14_f002b_c" => (f002b_c::tim14_add, timer::TIM14_REGISTERS, timer::TIM14_SIGNALS),
        "tim16" => (timer::tim16_add, timer::TIM16_REGISTERS, timer::TIM16_SIGNALS),
        "tim16_f002a" => (f002a::tim16_add, f002a::TIM16_REGISTERS, &[]),
        "usart" => (usart::add, usart::REGISTERS, usart::SIGNALS),
        "usart_f002a" => (f002a::usart_add, usart::REGISTERS, usart::SIGNALS),
        "usart_f002b" => (f002b::usart_add, usart::REGISTERS, usart::SIGNALS),
        "wwdg" => (wwdg::add, microsim_stm32::wwdg::REGISTERS, &[]),
        _ => f040_model(kind)
            .or_else(|| f031_model(kind))
            .or_else(|| f021_model(kind))
            .or_else(|| f032_model(kind))
            .or_else(|| l020_model(kind))
            .or_else(|| l090_model(kind))?,
    };
    Some(Model { add, registers, signals, optional: &[], unraised: &[] })
}

/// The same for the kinds that only the PY32F040 has.
fn f040_model(kind: &str) -> Option<Parts> {
    Some(match kind {
        "adc_f040" => (adc::f040::add, adc::f040::REGISTERS, &[]),
        "adc_f040_e" => (adc::f040::f040_e_add, adc::f040::REGISTERS, &[]),
        "can_f07x_e" => (can::f072_e_add, can::REGISTERS, can::SIGNALS),
        "comp3" => (comp::comp3_add, comp::REGISTERS, comp::SIGNALS),
        "comp3_f07x_e" => (comp::comp3_f07x_e_add, comp::REGISTERS, comp::SIGNALS),
        "comp_f040" => (comp::f040_add, comp::REGISTERS, comp::SIGNALS),
        "comp_f040_e" => (comp::f040_e_add, comp::REGISTERS, comp::SIGNALS),
        "ctc_f07x" => (ctc::add, ctc::REGISTERS, ctc::SIGNALS),
        "dac" => (dac::add, dac::REGISTERS, &[]),
        "dac_f07x_e" => (dac::f07x_e_add, dac::REGISTERS, &[]),
        "dbg_f040" => (dbg::f040_add, microsim_stm32::dbg::REGISTERS, &[]),
        "dbg_f040_e" => (dbg::f040_e_add, microsim_stm32::dbg::REGISTERS, &[]),
        "dma_f040" => (dma::f040_add, dma::F040_REGISTERS, &[]),
        "exti_f040" => (exti::f040_add, exti::F040_REGISTERS, &[]),
        "flash_f040" => (flash::f040_add, flash::F040_REGISTERS, &[]),
        "flash_f040_e" => (flash::f040_e_add, flash::F040_E_REGISTERS, &[]),
        "div" => (div::add, div::REGISTERS, &[]),
        "gpio_f040" => (gpio::f040_add, microsim_stm32::gpio::REGISTERS, &[]),
        "i2c_f040" => (i2c::f040_add, i2c::F040_REGISTERS, i2c::SMBUS_SIGNALS),
        "lcd" => (lcd::add, lcd::REGISTERS, &[]),
        "lcd_f040_e" => (lcd::f040_e_add, lcd::REGISTERS, &[]),
        "lptim_f040" => (lptim::f040_add, lptim::REGISTERS, &[]),
        "lptim_f040_e" => (lptim::f040_e_add, lptim::REGISTERS, &[]),
        "opa" => (opa::add, opa::REGISTERS, &[]),
        "opa_f07x" => (opa::f07x_add, opa::REGISTERS, &[]),
        "opa_f07x_e" => (opa::f07x_e_add, opa::REGISTERS, &[]),
        "pwr_f040" => (pwr::f040_add, pwr::F040_REGISTERS, &[]),
        "rcc_f040" => (rcc::f040_add, rcc::F040_REGISTERS, rcc::SIGNALS),
        "rcc_f040_e" => (rcc::f040_e_add, rcc::F040_REGISTERS, rcc::SIGNALS),
        "spi_f040" => (spi::f040_add, spi::F040_REGISTERS, spi::SIGNALS),
        "spi_f040_e" => (spi::f040_e_add, spi::F040_REGISTERS, spi::SIGNALS),
        "syscfg_f040" => (syscfg::f040::add, syscfg::f040::REGISTERS, &[]),
        "syscfg_f040_e" => (syscfg::f040::e_add, syscfg::f040::REGISTERS, &[]),
        "tim14_f040" => (f040::tim14_add, timer::TIM14_REGISTERS, timer::TIM14_SIGNALS),
        "tim15" => (f040::tim15_add, f040::TIM15_REGISTERS, f040::TIM15_SIGNALS),
        "tim15_f040_e" => (f040::e_tim15_add, f040::TIM15_REGISTERS, f040::TIM15_SIGNALS),
        "tim16_f040_e" => (f040::e_tim16_add, timer::TIM16_REGISTERS, timer::TIM16_SIGNALS),
        "tim16_f040" => (f040::tim16_add, timer::TIM16_REGISTERS, timer::TIM16_SIGNALS),
        "tim1_f040" => (f040::tim1_add, timer::TIM1_REGISTERS, timer::TIM1_SIGNALS),
        "tim1_f040_e" => (f040::e_tim1_add, timer::TIM1_REGISTERS, timer::TIM1_SIGNALS),
        "tim2_f040_e" => (f040::e_tim2_add, f040::TIM2_E_REGISTERS, f040::TIM2_SIGNALS),
        "tim2" => (f040::tim2_add, timer::TIM3_REGISTERS, f040::TIM2_SIGNALS),
        "tim3_f040" => (f040::tim3_add, timer::TIM3_REGISTERS, f040::TIM2_SIGNALS),
        "tim3_f040_e" => (f040::e_tim3_add, timer::TIM3_REGISTERS, f040::TIM2_SIGNALS),
        "tim6" => (f040::tim6_add, f040::TIM6_REGISTERS, &[]),
        "usart3_f040" => (usart::add, usart::REGISTERS, usart::SIGNALS),
        "usart_f040" => (usart::f040_add, usart::F040_REGISTERS, usart::SIGNALS),
        "usb" => (usb::add, usb::REGISTERS, &[]),
        _ => return None,
    })
}

/// The same for the kinds that only the PY32F031 has.
fn f031_model(kind: &str) -> Option<Parts> {
    Some(match kind {
        "adc_f031" => (adc::f031_add, adc::F031_REGISTERS, &[]),
        "comp_f031" => (comp::f031_add, comp::REGISTERS, comp::SIGNALS),
        "cordic" => (cordic::add, cordic::REGISTERS, &[]),
        "dbg_f031" => (dbg::f031_add, microsim_stm32::dbg::REGISTERS, &[]),
        "dma_f031" => (dma::f031_add, dma::REGISTERS, &[]),
        "exti_f031" => (exti::f031_add, exti::F040_REGISTERS, &[]),
        "flash_f031" => (flash::f031_add, flash::F031_REGISTERS, &[]),
        "gpio_f031" => (gpio::f031_add, microsim_stm32::gpio::REGISTERS, &[]),
        "i2c_f031" => (i2c::f031_add, i2c::F031_REGISTERS, i2c::SIGNALS),
        "lcd_f031" => (lcd::f031_add, lcd::F031_REGISTERS, &[]),
        "opa_f031" => (opa::f031_add, opa::F031_REGISTERS, &[]),
        "pwr_f031" => (pwr::f031_add, pwr::F031_REGISTERS, &[]),
        "rcc_f031" => (rcc::f031_add, rcc::F040_REGISTERS, rcc::SIGNALS),
        "spi_f031" => (spi::f031_add, spi::F031_REGISTERS, spi::SIGNALS),
        "syscfg_f031" => (syscfg::f040::f031_add, syscfg::f040::F031_REGISTERS, &[]),
        "lptim_f031" => (lptim::f031_add, lptim::REGISTERS, &[]),
        "tim1_f031" => (timer::f031::tim1_add, timer::TIM1_REGISTERS, timer::TIM1_SIGNALS),
        "tim2_f031" => (timer::f031::tim2_add, timer::TIM3_REGISTERS, timer::TIM3_SIGNALS),
        "tim14_f031" => (timer::f031::tim14_add, timer::TIM14_REGISTERS, timer::TIM14_SIGNALS),
        "tim16_f031" => (timer::f031::tim16_add, timer::TIM16_REGISTERS, timer::TIM16_SIGNALS),
        "usart_f031" => (usart::f031_add, usart::REGISTERS, usart::SIGNALS),
        _ => return None,
    })
}

/// The same for the kinds that only the PY32F021 has.
fn f021_model(kind: &str) -> Option<Parts> {
    Some(match kind {
        "gpio_f021" => (gpio::f021_add, microsim_stm32::gpio::REGISTERS, &[]),
        "opa_f021" => (opa::f021_add, opa::F031_REGISTERS, &[]),
        "pwr_f021" => (pwr::f021_add, pwr::F031_REGISTERS, &[]),
        "rcc_f021" => (rcc::f021_add, rcc::F040_REGISTERS, rcc::SIGNALS),
        "syscfg_f021" => (syscfg::f040::f021_add, syscfg::f040::F031_REGISTERS, &[]),
        _ => return None,
    })
}

/// The same for the kinds that only the PY32F032 has.
fn f032_model(kind: &str) -> Option<Parts> {
    Some(match kind {
        "adc_f032" => (adc::f032::add, adc::f032::REGISTERS, &[]),
        "comp_f032" => (comp::f032_add, comp::F032_COMP1_REGISTERS, comp::SIGNALS),
        "comp2_f032" => (comp::f032_add, comp::REGISTERS, comp::SIGNALS),
        "dbg_f032" => (dbg::f032_add, microsim_stm32::dbg::REGISTERS, &[]),
        "dma_f032" => (dma::f032_add, dma::F032_REGISTERS, &[]),
        "exti_f032" => (exti::f032_add, exti::F032_REGISTERS, &[]),
        "flash_f032" => (flash::f032::add, flash::f032::REGISTERS, &[]),
        "gpio_f032" => (gpio::f032_add, microsim_stm32::gpio::REGISTERS, &[]),
        "i2c_f032" => (i2c::f032_add, i2c::F032_REGISTERS, i2c::SIGNALS),
        "lptim_f032" => (lptim::f032_add, lptim::REGISTERS, &[]),
        "lpuart_f032" => (lpuart::add, lpuart::REGISTERS, lpuart::SIGNALS),
        "pwr_f032" => (pwr::f032_add, pwr::F032_REGISTERS, &[]),
        "opa_f032" => (opa::f032_add, opa::F032_REGISTERS[0], &[]),
        "opa2_f032" => (opa::f032_add, opa::F032_REGISTERS[1], &[]),
        "rcc_f032" => (rcc::f032_add, rcc::F032_REGISTERS, rcc::SIGNALS),
        "spi_f032" => (spi::f032_add, spi::F032_REGISTERS, spi::SIGNALS),
        "syscfg_f032" => (syscfg::f040::f032_add, syscfg::f040::F032_REGISTERS, &[]),
        "tim14_f032" => (f032::tim14_add, f032::TIM14_REGISTERS, timer::TIM14_SIGNALS),
        "tim16_f032" => (f032::tim16_add, f032::TIM16_REGISTERS, timer::TIM16_SIGNALS),
        "tim1_f032" => (f032::tim1_add, f032::TIM1_REGISTERS, timer::TIM1_SIGNALS),
        "uart_f032" => (uart::add, uart::REGISTERS, uart::SIGNALS),
        "usart_f032" => (usart::f032_add, usart::F032_REGISTERS, usart::SWAP_SIGNALS),
        "tim3_f032" => (f032::tim3_add, f032::TIM3_REGISTERS, f040::TIM2_SIGNALS),
        "vrefbuf_f032" => (vrefbuf::add, vrefbuf::REGISTERS, &[]),
        _ => return None,
    })
}

/// The same for the kinds that only the PY32L020 has.
fn l020_model(kind: &str) -> Option<Parts> {
    Some(match kind {
        "adc_l020" => (f002b_c::l020_adc_add, adc::REGISTERS, &[]),
        "flash_l020" => (f002b_c::l020_flash_add, flash::F002B_REGISTERS, &[]),
        "pwr_l020" => (f002b_c::l020_pwr_add, pwr::F002B_C_REGISTERS, &[]),
        "rcc_l020" => (rcc::l020_add, rcc::F003_REGISTERS, rcc::SIGNALS),
        _ => return None,
    })
}

/// The same for the kinds that only the PY32L090 has.
fn l090_model(kind: &str) -> Option<Parts> {
    Some(match kind {
        "adc_l090" => (adc::l090::add, adc::l090::REGISTERS, &[]),
        "comp2_l090" => (comp::l090_add, comp::REGISTERS, comp::SIGNALS),
        "comp_l090" => (comp::l090_add, comp::F032_COMP1_REGISTERS, comp::SIGNALS),
        "crc_l090" => (crc::l090_add, crc::L090_REGISTERS, &[]),
        "dac_l090" => (dac::l090_add, dac::L090_REGISTERS, &[]),
        "dbg_l090" => (dbg::l090_add, microsim_stm32::dbg::REGISTERS, &[]),
        "dma_l090" => (dma::l090_add, dma::L090_REGISTERS, &[]),
        "exti_l090" => (exti::l090_add, exti::L090_REGISTERS, &[]),
        "flash_l090" => (flash::l090::add, flash::l090::REGISTERS, &[]),
        "gpio_l090" => (gpio::l090_add, microsim_stm32::gpio::REGISTERS, &[]),
        "i2c_l090" => (i2c::l090_add, i2c::L090_REGISTERS, i2c::SMBUS_SIGNALS),
        "iwdg_l090" => (iwdg::l090_add, iwdg::L090_REGISTERS, &[]),
        "lcd_l090" => (lcd::l090::add, lcd::l090::REGISTERS, &[]),
        "lptim_l090" => (lptim::l090::add, lptim::l090::REGISTERS, lptim::l090::SIGNALS),
        "lpuart_l090" => (lpuart::l090_add, lpuart::REGISTERS, lpuart::SIGNALS),
        "opa_l090" => (opa::l090_add, opa::L090_REGISTERS, &[]),
        "pwm_l090" => (pwm::add, pwm::REGISTERS, pwm::SIGNALS),
        "pwr_l090" => (pwr::l090::add, pwr::l090::REGISTERS, &[]),
        "rcc_l090" => (rcc::l090::add, rcc::l090::REGISTERS, rcc::SIGNALS),
        "rtc_l090" => (rtc::l090::add, rtc::l090::REGISTERS, &[]),
        "spi_l090" => (spi::l090_add, spi::L090_REGISTERS, spi::SIGNALS),
        "syscfg_l090" => (syscfg::l090::add, syscfg::l090::REGISTERS, &[]),
        "tamp_l090" => (tamp::add, tamp::REGISTERS, &[]),
        "tim15_l090" => (l090::tim15_add, l090::TIM15_REGISTERS, l090::TIM15_SIGNALS),
        "tim16_l090" => (l090::tim16_add, f032::TIM16_REGISTERS, timer::TIM16_SIGNALS),
        "tim1_l090" => (l090::tim1_add, l090::TIM1_REGISTERS, timer::TIM1_SIGNALS),
        "tim2_l090" => (l090::tim2_add, l090::TIM2_REGISTERS, f040::TIM2_SIGNALS),
        "tim3_l090" => (l090::tim3_add, f032::TIM3_REGISTERS, f040::TIM2_SIGNALS),
        "tim6_l090" => (l090::tim6_add, f040::TIM6_REGISTERS, &[]),
        "tim7_l090" => (l090::tim7_add, f040::TIM6_REGISTERS, &[]),
        "uart_l090" => (uart::add, uart::REGISTERS, uart::SIGNALS),
        "vrefbuf_l090" => (vrefbuf::l090_add, vrefbuf::REGISTERS, &[]),
        "usart_l090" => (usart::l090_add, usart::L090_REGISTERS, usart::SWAP_SIGNALS),
        _ => return None,
    })
}

/// What NRST_MODE makes of PF2, or of the PY32F002B's PC0. Reference manual
/// V1.6 section 4.8.6: "0: Reset input only, 1: GPIO function".
pub(crate) fn nrst_mode(value: u32) -> Result<NrstMode, String> {
    Ok(if value == 0 { NrstMode::Input } else { NrstMode::Gpio })
}

/// The family file.
const FILE: &str = include_str!("../chips/f0/family.toml");

/// Every kind of peripheral in the series, by name.
///
/// Those of the other chips that differ from the PY32F030's in bits alone have
/// the same files, and so have those of the PY32F002B-C that differ from the
/// PY32F002B's in them, those of the PY32L020 that differ from the
/// PY32F002B-C's, and those of the PY32F021 that differ from the PY32F031's.
const KINDS: &[(&str, &str)] = &[
    ("adc", include_str!("../chips/f0/adc.toml")),
    ("adc_f002a", include_str!("../chips/f0/adc.toml")),
    ("adc_f002b", include_str!("../chips/f0/adc.toml")),
    ("adc_f002b_c", include_str!("../chips/f0/adc.toml")),
    ("adc_f031", include_str!("../chips/f0/adc_f031.toml")),
    ("adc_f032", include_str!("../chips/f0/adc_f032.toml")),
    ("adc_f040", include_str!("../chips/f0/adc_f040.toml")),
    ("adc_f040_e", include_str!("../chips/f0/adc_f040.toml")),
    ("adc_l020", include_str!("../chips/f0/adc.toml")),
    ("adc_l090", include_str!("../chips/f0/adc_l090.toml")),
    ("can", include_str!("../chips/f0/can.toml")),
    ("can_f07x_e", include_str!("../chips/f0/can.toml")),
    ("comp", include_str!("../chips/f0/comp.toml")),
    ("comp2_f032", include_str!("../chips/f0/comp2_f032.toml")),
    ("comp2_l090", include_str!("../chips/f0/comp2_l090.toml")),
    ("comp3", include_str!("../chips/f0/comp.toml")),
    ("comp3_f07x_e", include_str!("../chips/f0/comp.toml")),
    ("comp_f002b", include_str!("../chips/f0/comp.toml")),
    ("comp_f002b_c", include_str!("../chips/f0/comp.toml")),
    ("comp_f031", include_str!("../chips/f0/comp.toml")),
    ("comp_f032", include_str!("../chips/f0/comp_f032.toml")),
    ("comp_f040", include_str!("../chips/f0/comp.toml")),
    ("comp_f040_e", include_str!("../chips/f0/comp.toml")),
    ("comp_l090", include_str!("../chips/f0/comp_l090.toml")),
    ("cordic", include_str!("../chips/f0/cordic.toml")),
    ("crc", include_str!("../chips/f0/crc.toml")),
    ("crc_l090", include_str!("../chips/f0/crc_l090.toml")),
    ("ctc", include_str!("../chips/f0/ctc.toml")),
    ("ctc_f07x", include_str!("../chips/f0/ctc_f07x.toml")),
    ("dac", include_str!("../chips/f0/dac.toml")),
    ("dac_f07x_e", include_str!("../chips/f0/dac.toml")),
    ("dac_l090", include_str!("../chips/f0/dac_l090.toml")),
    ("dbg", include_str!("../chips/f0/dbg.toml")),
    ("dbg_f002a", include_str!("../chips/f0/dbg.toml")),
    ("dbg_f002b", include_str!("../chips/f0/dbg.toml")),
    ("dbg_f002b_c", include_str!("../chips/f0/dbg_f002b_c.toml")),
    ("dbg_f031", include_str!("../chips/f0/dbg_f031.toml")),
    ("dbg_f032", include_str!("../chips/f0/dbg_f032.toml")),
    ("dbg_f040", include_str!("../chips/f0/dbg.toml")),
    ("dbg_f040_e", include_str!("../chips/f0/dbg_f040_e.toml")),
    ("dbg_l090", include_str!("../chips/f0/dbg_l090.toml")),
    ("div", include_str!("../chips/f0/div.toml")),
    ("dma", include_str!("../chips/f0/dma.toml")),
    ("dma_f031", include_str!("../chips/f0/dma.toml")),
    ("dma_f032", include_str!("../chips/f0/dma_f032.toml")),
    ("dma_f040", include_str!("../chips/f0/dma_f040.toml")),
    ("dma_l090", include_str!("../chips/f0/dma_l090.toml")),
    ("exti", include_str!("../chips/f0/exti.toml")),
    ("exti_f002a", include_str!("../chips/f0/exti_f002a.toml")),
    ("exti_f002b", include_str!("../chips/f0/exti_f002b.toml")),
    ("exti_f031", include_str!("../chips/f0/exti_f040.toml")),
    ("exti_f032", include_str!("../chips/f0/exti_f032.toml")),
    ("exti_f040", include_str!("../chips/f0/exti_f040.toml")),
    ("exti_l090", include_str!("../chips/f0/exti_l090.toml")),
    ("flash", include_str!("../chips/f0/flash.toml")),
    ("flash_f002b", include_str!("../chips/f0/flash_f002b.toml")),
    ("flash_f002b_c", include_str!("../chips/f0/flash_f002b.toml")),
    ("flash_f031", include_str!("../chips/f0/flash_f031.toml")),
    ("flash_f032", include_str!("../chips/f0/flash_f032.toml")),
    ("flash_f040", include_str!("../chips/f0/flash_f040.toml")),
    ("flash_f040_e", include_str!("../chips/f0/flash_f040_e.toml")),
    ("flash_l020", include_str!("../chips/f0/flash_f002b.toml")),
    ("flash_l090", include_str!("../chips/f0/flash_l090.toml")),
    ("gpio", include_str!("../chips/f0/gpio.toml")),
    ("gpio_f002b", include_str!("../chips/f0/gpio.toml")),
    ("gpio_f021", include_str!("../chips/f0/gpio.toml")),
    ("gpio_f031", include_str!("../chips/f0/gpio.toml")),
    ("gpio_f032", include_str!("../chips/f0/gpio_f032.toml")),
    ("gpio_f040", include_str!("../chips/f0/gpio.toml")),
    ("gpio_l090", include_str!("../chips/f0/gpio_l090.toml")),
    ("i2c", include_str!("../chips/f0/i2c.toml")),
    ("i2c_f002a", include_str!("../chips/f0/i2c.toml")),
    ("i2c_f002b", include_str!("../chips/f0/i2c.toml")),
    ("i2c_f031", include_str!("../chips/f0/i2c_f031.toml")),
    ("i2c_f032", include_str!("../chips/f0/i2c_f032.toml")),
    ("i2c_f040", include_str!("../chips/f0/i2c_f040.toml")),
    ("i2c_l090", include_str!("../chips/f0/i2c_l090.toml")),
    ("iwdg", include_str!("../chips/f0/iwdg.toml")),
    ("iwdg_l090", include_str!("../chips/f0/iwdg_l090.toml")),
    ("lcd", include_str!("../chips/f0/lcd.toml")),
    ("lcd_f031", include_str!("../chips/f0/lcd_f031.toml")),
    ("lcd_f040_e", include_str!("../chips/f0/lcd.toml")),
    ("lcd_l090", include_str!("../chips/f0/lcd_l090.toml")),
    ("led", include_str!("../chips/f0/led.toml")),
    ("lptim", include_str!("../chips/f0/lptim.toml")),
    ("lptim_f002b", include_str!("../chips/f0/lptim.toml")),
    ("lptim_f002b_c", include_str!("../chips/f0/lptim.toml")),
    ("lptim_f031", include_str!("../chips/f0/lptim.toml")),
    ("lptim_f032", include_str!("../chips/f0/lptim_f032.toml")),
    ("lptim_f040", include_str!("../chips/f0/lptim.toml")),
    ("lptim_f040_e", include_str!("../chips/f0/lptim.toml")),
    ("lptim_l090", include_str!("../chips/f0/lptim_l090.toml")),
    ("lpuart_f032", include_str!("../chips/f0/lpuart_f032.toml")),
    ("lpuart_l090", include_str!("../chips/f0/lpuart_l090.toml")),
    ("opa", include_str!("../chips/f0/opa.toml")),
    ("opa2_f032", include_str!("../chips/f0/opa2_f032.toml")),
    ("opa_f021", include_str!("../chips/f0/opa_f031.toml")),
    ("opa_f031", include_str!("../chips/f0/opa_f031.toml")),
    ("opa_f032", include_str!("../chips/f0/opa_f032.toml")),
    ("opa_f07x", include_str!("../chips/f0/opa.toml")),
    ("opa_f07x_e", include_str!("../chips/f0/opa.toml")),
    ("opa_l090", include_str!("../chips/f0/opa_l090.toml")),
    ("pwm_l090", include_str!("../chips/f0/pwm_l090.toml")),
    ("pwr", include_str!("../chips/f0/pwr.toml")),
    ("pwr_f002a", include_str!("../chips/f0/pwr_f002a.toml")),
    ("pwr_f002b", include_str!("../chips/f0/pwr_f002b.toml")),
    ("pwr_f002b_c", include_str!("../chips/f0/pwr_f002b_c.toml")),
    ("pwr_f021", include_str!("../chips/f0/pwr_f031.toml")),
    ("pwr_f031", include_str!("../chips/f0/pwr_f031.toml")),
    ("pwr_f032", include_str!("../chips/f0/pwr_f032.toml")),
    ("pwr_f040", include_str!("../chips/f0/pwr_f040.toml")),
    ("pwr_l020", include_str!("../chips/f0/pwr_f002b_c.toml")),
    ("pwr_l090", include_str!("../chips/f0/pwr_l090.toml")),
    ("rcc", include_str!("../chips/f0/rcc.toml")),
    ("rcc_f002a", include_str!("../chips/f0/rcc_f002a.toml")),
    ("rcc_f002b", include_str!("../chips/f0/rcc_f002b.toml")),
    ("rcc_f002b_c", include_str!("../chips/f0/rcc_f002b_c.toml")),
    ("rcc_f003", include_str!("../chips/f0/rcc_f003.toml")),
    ("rcc_f021", include_str!("../chips/f0/rcc_f031.toml")),
    ("rcc_f031", include_str!("../chips/f0/rcc_f031.toml")),
    ("rcc_f032", include_str!("../chips/f0/rcc_f032.toml")),
    ("rcc_f040", include_str!("../chips/f0/rcc_f040.toml")),
    ("rcc_f040_e", include_str!("../chips/f0/rcc_f040.toml")),
    ("rcc_l020", include_str!("../chips/f0/rcc_f002b_c.toml")),
    ("rcc_l090", include_str!("../chips/f0/rcc_l090.toml")),
    ("rtc", include_str!("../chips/f0/rtc.toml")),
    ("rtc_l090", include_str!("../chips/f0/rtc_l090.toml")),
    ("spi", include_str!("../chips/f0/spi.toml")),
    ("spi_f002a", include_str!("../chips/f0/spi.toml")),
    ("spi_f002b", include_str!("../chips/f0/spi.toml")),
    ("spi_f002b_c", include_str!("../chips/f0/spi.toml")),
    ("spi_f031", include_str!("../chips/f0/spi_f031.toml")),
    ("spi_f032", include_str!("../chips/f0/spi_f032.toml")),
    ("spi_f040", include_str!("../chips/f0/spi_f040.toml")),
    ("spi_f040_e", include_str!("../chips/f0/spi_f040.toml")),
    ("spi_l090", include_str!("../chips/f0/spi_l090.toml")),
    ("syscfg", include_str!("../chips/f0/syscfg.toml")),
    ("syscfg_f002a", include_str!("../chips/f0/syscfg_f002a.toml")),
    ("syscfg_f002b", include_str!("../chips/f0/syscfg_f002b.toml")),
    ("syscfg_f002b_c", include_str!("../chips/f0/syscfg_f002b.toml")),
    ("syscfg_f021", include_str!("../chips/f0/syscfg_f031.toml")),
    ("syscfg_f031", include_str!("../chips/f0/syscfg_f031.toml")),
    ("syscfg_f032", include_str!("../chips/f0/syscfg_f032.toml")),
    ("syscfg_f040", include_str!("../chips/f0/syscfg_f040.toml")),
    ("syscfg_f040_e", include_str!("../chips/f0/syscfg_f040.toml")),
    ("syscfg_l090", include_str!("../chips/f0/syscfg_l090.toml")),
    ("tamp_l090", include_str!("../chips/f0/tamp_l090.toml")),
    ("tim1", include_str!("../chips/f0/tim1.toml")),
    ("tim14", include_str!("../chips/f0/tim14.toml")),
    ("tim14_f002b", include_str!("../chips/f0/tim14.toml")),
    ("tim14_f002b_c", include_str!("../chips/f0/tim14.toml")),
    ("tim14_f031", include_str!("../chips/f0/tim14.toml")),
    ("tim14_f032", include_str!("../chips/f0/tim14_f032.toml")),
    ("tim14_f040", include_str!("../chips/f0/tim14.toml")),
    ("tim15", include_str!("../chips/f0/tim15.toml")),
    ("tim15_f040_e", include_str!("../chips/f0/tim15.toml")),
    ("tim15_l090", include_str!("../chips/f0/tim15_l090.toml")),
    ("tim16", include_str!("../chips/f0/tim16.toml")),
    ("tim16_f002a", include_str!("../chips/f0/tim16_f002a.toml")),
    ("tim16_f031", include_str!("../chips/f0/tim16.toml")),
    ("tim16_f032", include_str!("../chips/f0/tim16_f032.toml")),
    ("tim16_f040", include_str!("../chips/f0/tim16.toml")),
    ("tim16_f040_e", include_str!("../chips/f0/tim16.toml")),
    ("tim16_l090", include_str!("../chips/f0/tim16_l090.toml")),
    ("tim1_f002a", include_str!("../chips/f0/tim1_f002a.toml")),
    ("tim1_f002b", include_str!("../chips/f0/tim1_f002a.toml")),
    ("tim1_f002b_c", include_str!("../chips/f0/tim1_f002a.toml")),
    ("tim1_f031", include_str!("../chips/f0/tim1_f031.toml")),
    ("tim1_f032", include_str!("../chips/f0/tim1_f032.toml")),
    ("tim1_f040", include_str!("../chips/f0/tim1_f040.toml")),
    ("tim1_f040_e", include_str!("../chips/f0/tim1_f040.toml")),
    ("tim1_l090", include_str!("../chips/f0/tim1_l090.toml")),
    ("tim2", include_str!("../chips/f0/tim2.toml")),
    ("tim2_f031", include_str!("../chips/f0/tim2_f031.toml")),
    ("tim2_f040_e", include_str!("../chips/f0/tim2_f040_e.toml")),
    ("tim2_l090", include_str!("../chips/f0/tim2_l090.toml")),
    ("tim3", include_str!("../chips/f0/tim3.toml")),
    ("tim3_f032", include_str!("../chips/f0/tim3_f032.toml")),
    ("tim3_f040", include_str!("../chips/f0/tim2.toml")),
    ("tim3_f040_e", include_str!("../chips/f0/tim2.toml")),
    ("tim3_l090", include_str!("../chips/f0/tim3_l090.toml")),
    ("tim6", include_str!("../chips/f0/tim6.toml")),
    ("tim6_l090", include_str!("../chips/f0/tim6_l090.toml")),
    ("tim7_l090", include_str!("../chips/f0/tim7_l090.toml")),
    ("uart_f032", include_str!("../chips/f0/uart_f032.toml")),
    ("uart_l090", include_str!("../chips/f0/uart_l090.toml")),
    ("usart", include_str!("../chips/f0/usart.toml")),
    ("usart3_f040", include_str!("../chips/f0/usart_f040.toml")),
    ("usart_f002a", include_str!("../chips/f0/usart.toml")),
    ("usart_f002b", include_str!("../chips/f0/usart.toml")),
    ("usart_f031", include_str!("../chips/f0/usart_f031.toml")),
    ("usart_f032", include_str!("../chips/f0/usart_f032.toml")),
    ("usart_f040", include_str!("../chips/f0/usart_f040.toml")),
    ("usart_l090", include_str!("../chips/f0/usart_l090.toml")),
    ("usb", include_str!("../chips/f0/usb.toml")),
    ("vrefbuf_f032", include_str!("../chips/f0/vrefbuf_f032.toml")),
    ("vrefbuf_l090", include_str!("../chips/f0/vrefbuf_l090.toml")),
    ("wwdg", include_str!("../chips/f0/wwdg.toml")),
];

/// The PY32F030, as its description files give it.
pub fn py32f030() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f030.toml"))?)
}

/// The PY32F003, as its description files give it.
pub fn py32f003() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f003.toml"))?)
}

/// The PY32F002A, as its description files give it.
pub fn py32f002a() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f002a.toml"))?)
}

/// The PY32F002B, as its description files give it.
pub fn py32f002b() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f002b.toml"))?)
}

/// The PY32F002B-C, as its description files give it.
pub fn py32f002b_c() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f002b_c.toml"))?)
}

/// The PY32F021, as its description files give it.
pub fn py32f021() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f021.toml"))?)
}

/// The PY32F031, as its description files give it.
pub fn py32f031() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f031.toml"))?)
}

/// The PY32F032, as its description files give it.
pub fn py32f032() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f032.toml"))?)
}

/// The PY32F040, as its description files give it.
pub fn py32f040() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f040.toml"))?)
}

/// The PY32F040-E, as its description files give it.
pub fn py32f040_e() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f040_e.toml"))?)
}

/// The PY32F071, as its description files give it.
pub fn py32f071() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f071.toml"))?)
}

/// The PY32F072, as its description files give it.
pub fn py32f072() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f072.toml"))?)
}

/// The PY32F071-E, as its description files give it.
pub fn py32f071_e() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f071_e.toml"))?)
}

/// The PY32F072-E, as its description files give it.
pub fn py32f072_e() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32f072_e.toml"))?)
}

/// The PY32L020, as its description files give it.
pub fn py32l020() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32l020.toml"))?)
}

/// The PY32L090, as its description files give it.
pub fn py32l090() -> Result<Chip, Error> {
    Ok(microsim_desc::load(FILE, KINDS, include_str!("../chips/f0/py32l090.toml"))?)
}
