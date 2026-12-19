//! The STM32G0 series, from its description files in `chips/g0`.
//!
//! The files cite their sources: the reference manual RM0444 and the
//! datasheet of each chip, such as DS12232 for the STM32G071.

use microsim_chipdesc::Chip;

use crate::Error;

/// The family file.
const FAMILY: &str = include_str!("../chips/g0/family.toml");

/// Every kind of peripheral in the series, by name.
const KINDS: &[(&str, &str)] = &[];

/// A chip of the series, from its chip file `chip` and the series' family
/// and kind files.
pub fn load(chip: &str) -> Result<Chip, Error> {
    Ok(microsim_chipdesc::load(FAMILY, KINDS, chip)?)
}

#[cfg(test)]
mod tests {
    use microsim_core::sim::Time;

    use super::*;
    use crate::reset::Temporization;
    use crate::{Config, Datasheet, Description, Family, Standalone, lse};

    /// A chip of the series with what a test needs: an Arm core, the
    /// memories, the option that building a chip reads, the LSE's pins and
    /// two peripherals on one vector.
    const CHIP: &str = r#"
name = "SAMPLE0"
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
PKG4 = { pins = { 1 = "PC14", 2 = "PC15" } }
"#;

    const DATASHEET: Datasheet = Datasheet {
        temporization: Temporization { typical: Time::from_us(1), maximum: Time::from_us(2) },
    };

    fn sample() -> &'static Description {
        let global = "interrupts = [\"global\"]";
        let kinds = [("port", ""), ("first", global), ("second", global)];
        let chip = microsim_chipdesc::load(FAMILY, &kinds, CHIP).unwrap();
        let description = Description::new(Family::G0, &chip, "SAMPLE0B", DATASHEET).unwrap();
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
        assert!(Standalone::new(Config::new(device).lse(lse::Lse::TYPICAL)).is_ok());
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
