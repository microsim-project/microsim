//! The STM32F3 series, from its description files in `chips/f3`.
//!
//! The files cite their sources: the reference manual RM0316 and the
//! datasheet of each chip, such as DocID026415 for the STM32F303xD/E.
//!
//! The series has a Cortex-M4 core, so its chips are built as a
//! [`v7m::Mcu`](microsim_arm::v7m::Mcu).

use microsim_desc::Chip;

use crate::clocks::{FlashLimits, apb_of};
use crate::memory_map::MemoryMap;
use crate::{
    Constructor, Context, Description, Direction, Error, Family, Model, PeripheralDescription, crc,
    dbg, dma, exti, flash, gate, gpio, hsi, i2c, iwdg, pwr, rcc, reset, rtc, signature, spi,
    syscfg, timer, usart, wwdg,
};

/// The family file.
const FAMILY: &str = include_str!("../chips/f3/family.toml");

/// Every kind of peripheral in the series, by name.
const KINDS: &[(&str, &str)] = &[
    ("adc", include_str!("../chips/f3/adc.toml")),
    ("adc_common", include_str!("../chips/f3/adc_common.toml")),
    ("can", include_str!("../chips/f3/can.toml")),
    ("comp", include_str!("../chips/f3/comp.toml")),
    ("crc", include_str!("../chips/f3/crc.toml")),
    ("dac", include_str!("../chips/f3/dac.toml")),
    ("dbgmcu", include_str!("../chips/f3/dbgmcu.toml")),
    ("dma1", include_str!("../chips/f3/dma1.toml")),
    ("dma2", include_str!("../chips/f3/dma2.toml")),
    ("exti", include_str!("../chips/f3/exti.toml")),
    ("flash", include_str!("../chips/f3/flash.toml")),
    ("fmc", include_str!("../chips/f3/fmc.toml")),
    ("gpio", include_str!("../chips/f3/gpio.toml")),
    ("i2c", include_str!("../chips/f3/i2c.toml")),
    ("i2sext", include_str!("../chips/f3/i2sext.toml")),
    ("iwdg", include_str!("../chips/f3/iwdg.toml")),
    ("opamp", include_str!("../chips/f3/opamp.toml")),
    ("pwr", include_str!("../chips/f3/pwr.toml")),
    ("rcc", include_str!("../chips/f3/rcc.toml")),
    ("rtc", include_str!("../chips/f3/rtc.toml")),
    ("spi", include_str!("../chips/f3/spi.toml")),
    ("syscfg", include_str!("../chips/f3/syscfg.toml")),
    ("tim1", include_str!("../chips/f3/tim1.toml")),
    ("tim15", include_str!("../chips/f3/tim15.toml")),
    ("tim16", include_str!("../chips/f3/tim16.toml")),
    ("tim17", include_str!("../chips/f3/tim17.toml")),
    ("tim20", include_str!("../chips/f3/tim20.toml")),
    ("tim2", include_str!("../chips/f3/tim2.toml")),
    ("tim3", include_str!("../chips/f3/tim3.toml")),
    ("tim6", include_str!("../chips/f3/tim6.toml")),
    ("tsc", include_str!("../chips/f3/tsc.toml")),
    ("usart", include_str!("../chips/f3/usart.toml")),
    ("usb", include_str!("../chips/f3/usb.toml")),
    ("wwdg", include_str!("../chips/f3/wwdg.toml")),
];

const STM32F303XE_FILE: &str = include_str!("../chips/f3/stm32f303xe.toml");

/// A chip of the series, from its chip file `chip` and the series' family
/// and kind files.
pub fn load(chip: &str) -> Result<Chip, Error> {
    Ok(microsim_desc::load(FAMILY, KINDS, chip)?)
}

/// The STM32F303xD/E, as its description files give it.
pub fn stm32f303xe() -> Result<Chip, Error> {
    load(STM32F303XE_FILE)
}

/// The model for a kind of peripheral of the series, if there is one.
pub(crate) fn model(kind: &str) -> Option<Model> {
    let mut signals: &[_] = &[];
    let mut optional: &[_] = &[];
    let (add, registers, unraised): (Constructor, _, &[_]) = match kind {
        "crc" => (crc::f3_add, crc::REGISTERS, &[]),
        "dbgmcu" => (dbg::f3::add, dbg::f3::REGISTERS, &[]),
        "dma1" | "dma2" => {
            optional = dma::F3_CHANNELS;
            (dma::f3_add, dma::REGISTERS, &[])
        }
        // EXTI never raises the comparators' interrupts: see exti::f3.
        "exti" => (exti::f3::add, exti::f3::REGISTERS, &["COMP1_2_3", "COMP4_5_6", "COMP7"]),
        "flash" => (flash::f3::add, flash::f3::REGISTERS, &[]),
        "gpio" => (gpio::add, gpio::REGISTERS, &[]),
        "i2c" => {
            signals = &[("SCL", Direction::Both), ("SDA", Direction::Both)];
            (i2c::f3_add, i2c::REGISTERS, &[])
        }
        "iwdg" => (iwdg::f3_add, iwdg::REGISTERS, &[]),
        "pwr" => (pwr::f3::add, pwr::f3::REGISTERS, &[]),
        "rcc" => (rcc::f3::add, rcc::f3::REGISTERS, &[]),
        "rtc" => {
            optional = rtc::BACKUP_REGISTERS;
            (RTC, rtc::F3_REGISTERS, &[])
        }
        "spi" => {
            signals = spi::SIGNALS;
            optional = spi::I2S_REGISTERS;
            (spi::f3_add, spi::REGISTERS, &[])
        }
        "syscfg" => (syscfg::f3::add, syscfg::f3::REGISTERS, &[]),
        "tim1" => {
            signals = timer::F3_TIM1_SIGNALS;
            (TIM1, timer::F3_TIM1_REGISTERS, &[])
        }
        "tim2" => {
            signals = timer::TIM3_SIGNALS;
            (TIM2, timer::F3_TIM2_REGISTERS, &[])
        }
        "tim3" => {
            signals = timer::TIM3_SIGNALS;
            (TIM3, timer::F3_TIM3_REGISTERS, &[])
        }
        "tim6" => (TIM6, timer::G0_TIM6_REGISTERS, &[]),
        "tim15" => {
            signals = timer::F3_TIM15_SIGNALS;
            (TIM15, timer::F3_TIM15_REGISTERS, &[])
        }
        "tim16" => {
            signals = timer::F3_TIM16_SIGNALS;
            (TIM16, timer::F3_TIM16_REGISTERS, &[])
        }
        "tim17" => {
            signals = timer::F3_TIM16_SIGNALS;
            (TIM17, timer::F3_TIM17_REGISTERS, &[])
        }
        "usart" => {
            signals = &[
                ("TX", Direction::Out),
                ("RX", Direction::In),
                ("CTS", Direction::In),
                ("RTS", Direction::Out),
            ];
            (usart::f3_add, usart::F3_REGISTERS, &[])
        }
        "wwdg" => (wwdg::f3_add, wwdg::REGISTERS, &[]),
        _ => return None,
    };
    Some(Model { add, registers, signals, optional, unraised })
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

/// The RTC, of the STM32F3's layout.
const RTC: Constructor = |description, chip, cx| rtc::add(&rtc::F3, description, chip, cx);

/// TIM1 and TIM8, which share their kind, but not their triggers.
const TIM1: Constructor = |description, chip, cx| {
    let caps = if description.name == "TIM8" { &timer::f3::TIM8 } else { &timer::f3::TIM1 };
    timer_add(caps, description, chip, cx);
};

const TIM2: Constructor =
    |description, chip, cx| timer_add(&timer::f3::TIM2, description, chip, cx);

/// TIM3 and TIM4, which share their kind, but not their triggers.
const TIM3: Constructor = |description, chip, cx| {
    let caps = if description.name == "TIM4" { &timer::f3::TIM4 } else { &timer::f3::TIM3 };
    timer_add(caps, description, chip, cx);
};

const TIM15: Constructor =
    |description, chip, cx| timer_add(&timer::f3::TIM15, description, chip, cx);
const TIM16: Constructor =
    |description, chip, cx| timer_add(&timer::f3::TIM16, description, chip, cx);
const TIM17: Constructor =
    |description, chip, cx| timer_add(&timer::f3::TIM17, description, chip, cx);

/// TIM6 and TIM7, which have no signals but their DMA request's.
const TIM6: Constructor =
    |description, chip, cx| timer_add(&timer::f3::TIM6, description, chip, cx);

impl Family {
    pub const F3: Family = Family {
        name: "STM32F3",
        model,
        flash_limits: FlashLimits::F3,
        // DocID026415 rev 5 table 13.
        lse_signals: ["OSC32_IN", "OSC32_OUT"],
        hse_signals: &[["OSC_IN", "OSC_OUT"]],
        // RM0316 rev 10 table 14: "Bit 16: WDG_SW 0: Hardware watchdog 1:
        // Software watchdog".
        watchdog_option: "WDG_SW",
        modelled_options: &["nBOOT1"],
        // DocID026415 rev 5 table 40.
        hsi: hsi::Symbols { hz: 8_000_000, frequency: "fHSI", start_up: "tSU(HSI)" },
        msi: None,
        // DocID026415 rev 5 table 41.
        lsi_start_up: "tsu(LSI)",
        // RM0316 rev 10 table 14 has no such option: NRST is a pin of its
        // own.
        nrst_option: "NRST_MODE",
        nrst_mode: |_| Err("the STM32F3 has no option NRST_MODE".into()),
        nrst_pulse: Some("VNF(NRST)"),
        reset: reset::Traits::STM32,
        remaps: &[],
        strengths: syscfg::f3::FAST_MODE_PLUS,
        stops: None,
        freezes: gate::freezes,
        lsco_over_port: false,
        rtc_domain_output: Some("power_switch"),
        factory: &[],
        calibration: signature::f3,
        unique_id: Some(signature::F3),
        memory_map: MemoryMap::PLAIN,
        memories_add: |_, _| {},
        options_check: |_, _| Ok(()),
        temperature_sensor: false,
    };
}

#[cfg(test)]
mod tests {
    use microsim_arm::v7m;
    use microsim_core::chip::BuildError;

    use super::*;
    use crate::{Config, CoreConfig, Description, Family};

    /// A chip of the series with what a test needs: an ARMv7-M core, the
    /// memories, the option bytes, the oscillators' pins and their ports, and a
    /// peripheral past IRQ63.
    const CHIP: &str = r#"
name = "SAMPLE3"
documents = ["DocID026415"]
signals = ["OSC_IN", "OSC_OUT", "OSC32_IN", "OSC32_OUT"]

[core.armv7m]
cpuid = 0x410F_C241
priority_bits = 4
interrupts = 85
dsp = true
fpu = true
mpu = true
bit_band = true
reset_hz = 8_000_000
systick = { divider = 8, calibration = 9000 }

[memory]
flash = { space = "main", start = 0x0800_0000 }
sram = { space = "main", start = 0x2000_0000, size = 0x1_0000 }

[part]
SAMPLE3E = { package = "PKG4", memory = { flash = 0x8_0000 } }

[peripheral.GPIOC]
kind = "port"
base = 0x4800_0800
size = 0x400

[peripheral.GPIOF]
kind = "port"
base = 0x4800_1400
size = 0x400

[peripheral.SPI4]
kind = "late"
base = 0x4001_3C00
size = 0x400
interrupts = { global = 84 }

# WDG_SW = 1 and nRST_STOP = 1, as shipped.
[fuse.USER]
at = 0
shipped = 0x0003_0000
checked = true

[fuse.USER.fields]
WDG_SW = 16
nRST_STOP = 17

[pad]
PC14 = { functions = ["OSC32_IN"], checked = true }
PC15 = { functions = ["OSC32_OUT"], checked = true }
PF0 = { functions = ["OSC_IN"], checked = true }
PF1 = { functions = ["OSC_OUT"], checked = true }

[package]
PKG4 = { count = 4, pins = { 1 = "PC14", 2 = "PC15", 3 = "PF0", 4 = "PF1" } }

[parameter.tRSTTEMPO]
type = "time"
typical = "1 us"
maximum = "2 us"
checked = true

[parameter."VNF(NRST)"]
type = "time"
minimum = "500 ns"
checked = true

[parameter.fHSI]
type = "frequency"
typical = "8 MHz"
checked = true

[parameter."tSU(HSI)"]
type = "time"
maximum = "2 us"
checked = true

[parameter.fLSI]
type = "frequency"
typical = "40 kHz"
checked = true

[parameter."tsu(LSI)"]
type = "time"
maximum = "85 us"
checked = true
"#;

    fn sample() -> &'static Description {
        let kinds = [("port", ""), ("late", "interrupts = [\"global\"]")];
        let chip = microsim_desc::load(FAMILY, &kinds, CHIP).unwrap();
        let description = Description::new(Family::F3, &chip, "SAMPLE3E").unwrap();
        Box::leak(Box::new(description))
    }

    fn refusal(why: &str) -> Option<BuildError> {
        Some(BuildError::Config { chip: "SAMPLE3E".into(), why: why.into() })
    }

    /// The family file loads, and a chip of the series builds from it around
    /// an ARMv7-M core, with its peripherals unmodelled, one of them past
    /// IRQ63.
    #[test]
    fn a_chip_of_the_series_builds_around_an_armv7m_core() {
        let device = sample();
        assert_eq!((device.family, device.reset_hz), (Family::F3, 8_000_000));
        let CoreConfig::Armv7m(core) = device.core else { panic!("not an ARMv7-M core") };
        assert_eq!((core.irq_count, core.priority_bits), (85, 4));
        assert_eq!((core.dsp, core.fpu, core.mpu), (true, true, true));
        assert_eq!(device.peripheral("SPI4").unwrap().interrupts, [84]);
        assert!(v7m::Standalone::new(device).is_ok());
    }

    /// A chip with an ARMv7-M core is not built around the ARMv6-M one.
    #[cfg(feature = "armv6m")]
    #[test]
    fn a_chip_of_the_series_is_not_built_around_an_armv6m_core() {
        assert_eq!(
            crate::Standalone::new(sample()).err(),
            refusal("its core is ARMv7-M: build it as a v7m::Mcu")
        );
    }

    /// DocID026415 rev 5 table 13: PC14-OSC32_IN, PC15-OSC32_OUT,
    /// PF0-OSC_IN and PF1-OSC_OUT.
    #[test]
    fn the_crystals_go_on_osc_in_and_osc_out_and_osc32_in_and_osc32_out() {
        let device = sample();
        assert_eq!(device.lse_pins, Some(["PC14".into(), "PC15".into()]));
        assert_eq!(device.hse_pins, Some(["PF0".into(), "PF1".into()]));
    }

    /// RM0316 rev 10 table 14: "Bit 16: WDG_SW 0: Hardware watchdog". The
    /// hardware watchdog runs from reset, which a chip without a model of
    /// its IWDG cannot do.
    #[test]
    fn the_hardware_watchdog_is_refused_without_a_model_of_the_iwdg() {
        let config = Config::new(sample()).option("WDG_SW", 0);
        assert_eq!(
            v7m::Standalone::new(config).err(),
            refusal(
                "option WDG_SW selects the hardware watchdog, which runs from reset, but the \
                 IWDG has no model"
            )
        );
    }

    /// An option whose effect is not modelled has to be as shipped.
    #[test]
    fn an_option_whose_effect_is_not_modelled_is_refused_unless_as_shipped() {
        let config = Config::new(sample()).option("nRST_STOP", 0);
        assert_eq!(
            v7m::Standalone::new(config).err(),
            refusal(
                "option nRST_STOP is 0b0, not 0b1 as shipped, and what it does is not modelled"
            )
        );
    }
}
