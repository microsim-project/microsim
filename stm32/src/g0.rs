//! The STM32G0 series, from its description files in `chips/g0`.
//!
//! The files cite their sources: the reference manual RM0444 and the
//! datasheet of each chip, such as DS12232 for the STM32G071.

use microsim_desc::Chip;

use crate::clocks::FlashLimits;
use crate::memory_map::MemoryMap;
use crate::{
    Constructor, Direction, Error, Family, Model, common_model, exti, gate, hsi, lptim, pwr, rcc,
    reset, rtc, signature, spi, syscfg, tamp, timer, usart,
};

/// The family file.
const FAMILY: &str = include_str!("../chips/g0/family.toml");

/// Every kind of peripheral in the series, by name.
const KINDS: &[(&str, &str)] = &[
    ("adc", include_str!("../chips/g0/adc.toml")),
    ("cec", include_str!("../chips/g0/cec.toml")),
    ("comp", include_str!("../chips/g0/comp.toml")),
    ("crc", include_str!("../chips/g0/crc.toml")),
    ("dac", include_str!("../chips/g0/dac.toml")),
    ("dbg", include_str!("../chips/g0/dbg.toml")),
    ("dma", include_str!("../chips/g0/dma.toml")),
    ("dmamux", include_str!("../chips/g0/dmamux.toml")),
    ("exti", include_str!("../chips/g0/exti.toml")),
    ("flash", include_str!("../chips/g0/flash.toml")),
    ("gpio", include_str!("../chips/g0/gpio.toml")),
    ("i2c", include_str!("../chips/g0/i2c.toml")),
    ("iwdg", include_str!("../chips/g0/iwdg.toml")),
    ("lptim", include_str!("../chips/g0/lptim.toml")),
    ("lpuart", include_str!("../chips/g0/lpuart.toml")),
    ("pwr", include_str!("../chips/g0/pwr.toml")),
    ("rcc", include_str!("../chips/g0/rcc.toml")),
    ("rtc", include_str!("../chips/g0/rtc.toml")),
    ("spi", include_str!("../chips/g0/spi.toml")),
    ("syscfg", include_str!("../chips/g0/syscfg.toml")),
    ("tamp", include_str!("../chips/g0/tamp.toml")),
    ("tim1", include_str!("../chips/g0/tim1.toml")),
    ("tim14", include_str!("../chips/g0/tim14.toml")),
    ("tim15", include_str!("../chips/g0/tim15.toml")),
    ("tim16", include_str!("../chips/g0/tim16.toml")),
    ("tim2", include_str!("../chips/g0/tim2.toml")),
    ("tim3", include_str!("../chips/g0/tim3.toml")),
    ("tim6", include_str!("../chips/g0/tim6.toml")),
    ("ucpd", include_str!("../chips/g0/ucpd.toml")),
    ("usart", include_str!("../chips/g0/usart.toml")),
    ("vrefbuf", include_str!("../chips/g0/vrefbuf.toml")),
    ("wwdg", include_str!("../chips/g0/wwdg.toml")),
];

const STM32G071_FILE: &str = include_str!("../chips/g0/stm32g071.toml");

/// A chip of the series, from its chip file `chip` and the series' family
/// and kind files.
pub fn load(chip: &str) -> Result<Chip, Error> {
    Ok(microsim_desc::load(FAMILY, KINDS, chip)?)
}

/// The STM32G071x8/xB, as its description files give it.
pub fn stm32g071() -> Result<Chip, Error> {
    load(STM32G071_FILE)
}

/// The model for a kind of peripheral of the series, if there is one.
pub(crate) fn model(kind: &str) -> Option<Model> {
    let (add, registers, signals): (Constructor, _, &[_]) = match kind {
        "exti" => (exti::add, exti::G0_REGISTERS, &[]),
        "lptim" => (lptim::add, lptim::REGISTERS, &[("OUT", Direction::Out)]),
        "lpuart" => (
            usart::lpuart_add,
            usart::LPUART_REGISTERS,
            &[
                ("TX", Direction::Out),
                ("RX", Direction::In),
                ("CTS", Direction::In),
                ("RTS_DE", Direction::Out),
            ],
        ),
        "pwr" => (PWR, pwr::G0_REGISTERS, &[]),
        "rcc" => (rcc::g0_add, rcc::G0_REGISTERS, &[("MCO", Direction::Out)]),
        // The timestamp, the reference clock and the outputs are refused.
        "rtc" => (RTC, rtc::G0_REGISTERS, &[]),
        "spi" => return Some(spi::G0_MODEL),
        "syscfg" => return Some(syscfg::G0_MODEL),
        // The tamper inputs are refused.
        "tamp" => (tamp::add, tamp::REGISTERS, &[]),
        "tim1" => (TIM1, timer::G0_TIM1_REGISTERS, timer::TIM1_SIGNALS),
        "tim2" => (TIM2, timer::G0_TIM2_REGISTERS, timer::TIM3_SIGNALS),
        "tim3" => (TIM3, timer::G0_TIM3_REGISTERS, timer::TIM3_SIGNALS),
        "tim6" => (TIM6, timer::G0_TIM6_REGISTERS, &[]),
        "tim14" => (TIM14, timer::TIM14_REGISTERS, timer::TIM14_SIGNALS),
        "tim15" => (TIM15, timer::G0_TIM15_REGISTERS, timer::TIM15_SIGNALS),
        "tim16" => (TIM16, timer::TIM16_REGISTERS, timer::TIM16_SIGNALS),
        _ => return common_model(kind),
    };
    Some(Model { add, registers, signals, optional: &[], unraised: &[] })
}

const PWR: Constructor = |description, chip, cx| {
    let layout = if cx.is_revision(&["B", "Y"]) { &pwr::G0_B_Y } else { &pwr::G0 };
    pwr::add(layout, description, chip, cx);
};
const RTC: Constructor = |description, chip, cx| rtc::add(&rtc::G0, description, chip, cx);
const TIM1: Constructor = |description, _, cx| timer::add(&timer::g0::TIM1, description, cx);
const TIM2: Constructor = |description, _, cx| timer::add(&timer::g0::TIM2, description, cx);
const TIM3: Constructor = |description, _, cx| timer::add(&timer::g0::TIM3, description, cx);
/// TIM6 and TIM7, which have no signals but their DMA request's.
const TIM6: Constructor = |description, _, cx| timer::add(&timer::g0::TIM6, description, cx);
const TIM14: Constructor = |description, _, cx| timer::add(&timer::g0::TIM14, description, cx);
const TIM15: Constructor = |description, _, cx| timer::add(&timer::g0::TIM15, description, cx);
/// TIM16 and TIM17.
///
/// The two share their kind of peripheral, but TI1SEL selects different
/// sources (RM0444 rev 6 sections 25.6.18 and 25.6.20), so the
/// peripheral's name chooses between them. So does the chip's revision, as B
/// has an erratum in both.
const TIM16: Constructor = |description, _, cx| {
    let caps = match (description.name.as_str(), cx.is_revision(&["B"])) {
        ("TIM17", false) => &timer::g0::TIM17,
        ("TIM17", true) => &timer::g0::TIM17_B,
        (_, false) => &timer::g0::TIM16,
        (_, true) => &timer::g0::TIM16_B,
    };
    timer::add(caps, description, cx);
};

impl Family {
    pub const G0: Family = Family {
        name: "STM32G0",
        model,
        flash_limits: FlashLimits::G0,
        // DS12232 rev 5 table 12: the LSE has OSC32_IN and OSC32_OUT, the
        // HSE OSC_IN and OSC_OUT.
        lse_signals: ["OSC32_IN", "OSC32_OUT"],
        hse_signals: &[["OSC_IN", "OSC_OUT"]],
        // RM0444 rev 6 section 3.7.8.
        watchdog_option: "IWDG_SW",
        modelled_options: &[],
        // DS12232 rev 5 table 41.
        hsi: hsi::Symbols { hz: 16_000_000, frequency: "fHSI16", start_up: "tsu(HSI16)" },
        msi: None,
        lsi_start_up: "tSU(LSI)",
        nrst_option: "NRST_MODE",
        nrst_mode: reset::NrstMode::from_option,
        nrst_pulse: Some("VNF(NRST)"),
        reset: reset::Traits::STM32,
        remaps: syscfg::REMAPS,
        strengths: syscfg::G0_FAST_MODE_PLUS,
        stops: Some(pwr::stops),
        freezes: gate::freezes,
        // As a revision B STM32G071 on a NUCLEO-G071RB has it: see rcc::lsco.
        lsco_over_port: true,
        // RM0444 rev 6 section 4.1.2 and DS12232 rev 5 table 52 note 2: PC13,
        // PC14 and PC15.
        rtc_domain_output: Some("power_switch"),
        factory: &[],
        calibration: signature::g0,
        unique_id: Some(signature::G0),
        memory_map: MemoryMap::PLAIN,
        memories_add: |_, _| {},
        options_check: |_, _| Ok(()),
        temperature_sensor: false,
    };
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{Description, Family, Standalone};

    /// A chip of the series with what a test needs: an Arm core, the
    /// memories, the option that building a chip reads, the LSE's pins and
    /// two peripherals on one vector.
    const CHIP: &str = r#"
name = "SAMPLE0"
documents = ["DS12232"]
signals = ["OSC32_IN", "OSC32_OUT"]

[core.arm]
cpuid = 0x410C_C601
priority_bits = 2
interrupts = 32
vtor = true
multiply_cycles = 1
reset_hz = 16_000_000
systick = { divider = 8, calibration = 1000 }

[memory]
flash = { space = "main", start = 0x0800_0000 }
sram = { space = "main", start = 0x2000_0000, size = 0x9000 }

[part]
SAMPLE0B = { package = "PKG4", memory = { flash = 0x2_0000 } }

[peripheral.GPIOC]
kind = "port"
base = 0x5000_0800
size = 0x400

[peripheral.FIRST]
kind = "first"
base = 0x4000_4800
size = 0x400
interrupts = { global = 29 }

[peripheral.SECOND]
kind = "second"
base = 0x4000_4C00
size = 0x400
interrupts = { global = 29 }

# IWDG_SW = 1: the watchdog is started by software.
[fuse.OPTR]
at = 0
shipped = 0x0001_0000
checked = true

[fuse.OPTR.fields]
IWDG_SW = 16

[pad]
PC14 = { functions = ["OSC32_IN"], checked = true }
PC15 = { functions = ["OSC32_OUT"], checked = true }

[package]
PKG4 = { count = 2, pins = { 1 = "PC14", 2 = "PC15" } }

[parameter]
tRSTTEMPO = { type = "time", typical = "1 us", maximum = "2 us", checked = true }
"VNF(NRST)" = { type = "time", minimum = "350 ns", checked = true }
fHSI16 = { type = "frequency", typical = "16 MHz", checked = true }
"tsu(HSI16)" = { type = "time", typical = "0.8 us", checked = true }
fLSI = { type = "frequency", typical = "32 kHz", checked = true }
"tSU(LSI)" = { type = "time", typical = "80 us", checked = true }
"#;

    fn sample() -> &'static Description {
        let global = "interrupts = [\"global\"]";
        let kinds = [("port", ""), ("first", global), ("second", global)];
        let chip = microsim_desc::load(FAMILY, &kinds, CHIP).unwrap();
        let description = Description::new(Family::G0, &chip, "SAMPLE0B").unwrap();
        Box::leak(Box::new(description))
    }

    /// The family file loads, and a chip of the series builds from it, with
    /// its peripherals unmodelled.
    #[test]
    fn a_chip_of_the_series_builds() {
        let device = sample();
        assert_eq!((device.family, device.reset_hz), (Family::G0, 16_000_000));
        assert!(Standalone::new(device).is_ok());
    }

    /// The LSE crystal goes on OSC32_IN and OSC32_OUT, which are not the
    /// HSE's pins on the G0.
    ///
    /// DS12232 rev 5 table 12: PC14-OSC32_IN and PC15-OSC32_OUT, and the
    /// HSE's OSC_IN on PF0.
    #[test]
    fn the_lse_crystal_goes_on_osc32_in_and_osc32_out() {
        let device = sample();
        assert_eq!(device.lse_pins, Some(["PC14".into(), "PC15".into()]));
    }

    /// Several peripherals may request one vector, as the STM32G071's
    /// USART3, USART4 and LPUART1 do.
    ///
    /// RM0444 rev 6 table 61, position 29: "USART3 + USART4 + LPUART1".
    #[test]
    fn two_peripherals_may_share_a_vector() {
        let device = sample();
        let first = device.peripheral("FIRST").unwrap();
        let second = device.peripheral("SECOND").unwrap();
        assert_eq!((&first.interrupts[..], &second.interrupts[..]), (&[29][..], &[29][..]));
        assert!(Standalone::new(device).is_ok());
    }
}
