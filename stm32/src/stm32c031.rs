//! The STM32C031, built from its description in `chips/c0`.

use std::sync::OnceLock;

pub use crate::{Config, Mcu, Param, Standalone, Stop};
use crate::{Description, Error, Family};

/// The part that [`device`] is: the STM32C031 with 32 KiB of flash and
/// 12 KiB of RAM in an LQFP48, whose pins carry every pad.
pub const PART: &str = "STM32C031C6T";

/// A part of the STM32C031, such as `"STM32C031F6P"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::C0, &crate::c0::stm32c031()?, name)
}

/// The STM32C031 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests {
    use microsim_asm::thumb_asm;
    use microsim_core::peripheral::Reset;
    use microsim_core::sim::Time;
    use microsim_core::sim::net::Level;
    use microsim_core::units::Frequency;
    use microsim_desc::Limits;
    use microsim_loader::{EM_ARM, parse_elf};

    use super::*;

    /// DS13867 rev 4 table 12: the TSSOP20 has PB7 on pin 1 but no PB10,
    /// and no package has PC0.
    #[test]
    fn a_part_has_only_the_pins_of_its_package() {
        let tssop20: &'static Description = Box::leak(Box::new(part("STM32C031F6P").unwrap()));
        let tssop20 = Standalone::new(tssop20).unwrap();
        assert!(tssop20.pad("PB7").is_ok());
        assert!(tssop20.pad("PB10").is_err());
        let lqfp48 = Standalone::new(device()).unwrap();
        assert!(lqfp48.pad("PB10").is_ok());
        assert!(lqfp48.pad("PC0").is_err());
    }

    /// DS13867 rev 4 table 2: 16 Kbytes of flash on the x4 parts, 32 on the
    /// x6, and 12 Kbytes of SRAM on both.
    #[test]
    fn a_part_has_the_flash_of_its_size() {
        let x4 = part("STM32C031K4T").unwrap();
        assert_eq!((x4.flash, x4.ram), ((0x0800_0000, 0x4000), (0x2000_0000, 0x3000)));
        assert_eq!(device().flash, (0x0800_0000, 0x8000));
    }

    /// PF2 carries NRST on every package, and FLASH_OPTR is shipped as
    /// RM0490 gives it.
    ///
    /// DS13867 rev 4 table 12: pin PF2-NRST, with NRST as an additional
    /// function. RM0490 rev 6 table 18: the factory value of FLASH_OPTR,
    /// bits 31 to 0, is 0 0 1 1 1 1 1 1 1 1 1 X 1 1 1 1 1 1 1 1 1 1 1 0 1 0
    /// 1 0 1 0 1 0.
    #[test]
    fn pf2_carries_nrst_and_the_option_bytes_are_as_shipped() {
        for name in ["STM32C031F6P", "STM32C031G6U", "STM32C031K6T", "STM32C031C6T"] {
            assert_eq!(part(name).unwrap().nrst.as_deref(), Some("PF2"), "{name}");
        }
        let [optr] = &device().options[..] else { panic!("one word of options") };
        assert_eq!(optr.shipped & !(1 << 20), 0x3FEF_FEAA);
    }

    /// DS13867 rev 4 table 26: tRSTTEMPO, the "POR temporization when VDD
    /// crosses VPOR", is 270 µs typical and 500 µs at most.
    #[test]
    fn the_temporization_is_270_us_typical_and_500_us_at_most() {
        let tempo = device().temporization;
        let (typical, maximum) = (Some(Time::from_us(270)), Some(Time::from_us(500)));
        assert_eq!(tempo, Limits { minimum: None, typical, maximum });
    }

    /// DS13867 rev 4 table 41: fHSI48 is 47.92 to 48.40 MHz at 3 V and 30 °C,
    /// and drifts by -2.5 to 2 % over temperature and VDD. tsu(HSI48) is 1.4 µs
    /// typical and 1.8 µs at most.
    #[test]
    fn the_hsi_is_as_table_41_has_it() {
        let hz = |hz| Some(Frequency::from_hz(hz));
        let limits =
            Limits { minimum: hz(46_722_000), typical: hz(48_000_000), maximum: hz(49_368_000) };
        assert_eq!(device().hsi_frequency, limits);
        let ns = |ns| Some(Time::from_ns(ns));
        let limits = Limits { minimum: None, typical: ns(1_400), maximum: ns(1_800) };
        assert_eq!(device().hsi_start_up, limits);
    }

    /// DS13867 rev 4 table 42: fLSI is 29.5 to 34 kHz over voltage and
    /// temperature, and 32 kHz typical. tSU(LSI) is 80 µs typical and 130 µs at
    /// most.
    #[test]
    fn the_lsi_is_as_table_42_has_it() {
        let hz = |hz| Some(Frequency::from_hz(hz));
        let limits = Limits { minimum: hz(29_500), typical: hz(32_000), maximum: hz(34_000) };
        assert_eq!(device().lsi_frequency, limits);
        let (typical, maximum) = (Some(Time::from_us(80)), Some(Time::from_us(130)));
        assert_eq!(device().lsi_start_up, Limits { minimum: None, typical, maximum });
    }

    #[test]
    fn a_part_the_chip_does_not_have_is_refused() {
        let error = part("STM32C031F8P").unwrap_err();
        assert_eq!(error.message, "STM32C031 has no part STM32C031F8P");
    }

    /// Enables GPIOA and drives PA5 high, unless GPIOA is clocked
    /// already, which it is not after a reset (RM0490 rev 6 section 6.4.12).
    const PA5_ON_ONCE: &[u8] = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40021034 @ RCC_IOPENR
            ldr r1, [r0]
            cmp r1, #0
            bne seen
            movs r1, #1
            str r1, [r0]
            ldr r0, =0x50000000 @ GPIOA_MODER: PA5 an output
            ldr r1, =0xEBFFF7FF
            str r1, [r0]
            ldr r0, =0x50000018 @ GPIOA_BSRR
            movs r1, #0x20
            str r1, [r0]
        seen:
            b seen
        "
    );

    /// A reset puts the pins and RCC back as they were after power-on, and the
    /// firmware starts again from its reset vector.
    ///
    /// RM0490 rev 6 section 6.1.2: "System reset sets all registers to their
    /// reset values except the reset flags" in RCC_CSR2 and the RTC domain's
    /// registers.
    #[test]
    fn a_reset_starts_the_firmware_again() {
        let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
        mcu.load(&parse_elf(PA5_ON_ONCE, EM_ARM).unwrap()).unwrap();
        let pa5 = mcu.pad("PA5").unwrap();
        assert_eq!(mcu.advance_to(Time::from_us(10)), Ok(Stop::Deadline));
        assert_eq!(mcu.nets().level(pa5), Level::High);
        mcu.reset(Reset::External).unwrap();
        assert_eq!(mcu.nets().level(pa5), Level::Floating);
        assert_eq!(mcu.advance_to(Time::from_us(20)), Ok(Stop::Deadline));
        assert_eq!(mcu.nets().level(pa5), Level::High);
    }
}
