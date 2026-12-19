//! The STM32C031, built from its description in `chips/c0`.

use std::sync::OnceLock;

use microsim_core::sim::Time;

use crate::reset::Temporization;
use crate::{Datasheet, Description, Error, Family};

pub use crate::{Config, Mcu, Standalone, StartUp, Stop};

/// The part that [`device`] is: the STM32C031 with 32 KiB of flash and
/// 12 KiB of RAM in an LQFP48, whose pins carry every pad.
pub const PART: &str = "STM32C031C6T";

/// What the STM32C031's datasheet, DS13867 rev 4, gives that its
/// description files do not.
pub const DATASHEET: Datasheet = Datasheet {
    // Table 26: tRSTTEMPO 270 µs typical, 500 µs at most.
    temporization: Temporization { typical: Time::from_us(270), maximum: Time::from_us(500) },
};

/// A part of the STM32C031, such as `"STM32C031F6P"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::C0, &crate::c0::stm32c031()?, name, DATASHEET)
}

/// The STM32C031 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests {
    use super::*;
    use microsim_asm::thumb_asm;
    use microsim_core::peripheral::Reset;
    use microsim_core::sim::Time;
    use microsim_core::sim::net::Level;
    use microsim_loader::{EM_ARM, parse_elf};

    /// DS13867 rev 4 table 12: the TSSOP20 has PB7 on pin 1 but no PB10,
    /// and no package has PC0.
    #[test]
    fn a_part_has_only_the_pins_of_its_package() {
        let tssop20: &'static Description = Box::leak(Box::new(part("STM32C031F6P").unwrap()));
        let tssop20 = Standalone::new(tssop20).unwrap();
        assert!(tssop20.pin("PB7").is_ok());
        assert!(tssop20.pin("PB10").is_err());
        let lqfp48 = Standalone::new(device()).unwrap();
        assert!(lqfp48.pin("PB10").is_ok());
        assert!(lqfp48.pin("PC0").is_err());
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
        let mut mcu = Standalone::new(Config::new(device()).start_up(StartUp::Skip)).unwrap();
        mcu.load(&parse_elf(PA5_ON_ONCE, EM_ARM).unwrap()).unwrap();
        let pa5 = mcu.pin("PA5").unwrap();
        assert_eq!(mcu.run_to(Time::from_us(10)), Ok(Stop::Deadline));
        assert_eq!(mcu.nets().level(pa5), Level::High);
        mcu.reset(Reset::External).unwrap();
        assert_eq!(mcu.nets().level(pa5), Level::Floating);
        assert_eq!(mcu.run_to(Time::from_us(20)), Ok(Stop::Deadline));
        assert_eq!(mcu.nets().level(pa5), Level::High);
    }
}
