//! What PWR has more on the STM32U595 and STM32U5A5: RM0456 rev 7 section
//! 10.10.

use super::*;
use crate::adc::u5::tests::what;
use crate::stm32u595;

/// The chip with PWR's clock.
fn u595() -> Standalone {
    let config = Config::new(stm32u595::device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
    mcu.write(RCC_AHB3ENR, Size::Word, PWREN).unwrap();
    mcu
}

/// Section 10.10.41: PWR_CR4 has the bits of the pages of SRAM1, SRAM3 and
/// SRAM5, and "Reset value: 0x0000 0000".
#[test]
fn cr4_keeps_the_pages_of_the_larger_srams_until_a_reset() {
    let mut mcu = u595();
    write(&mut mcu, reg::CR4, 0x1FFF_7DFF).unwrap();
    assert_eq!(read(&mut mcu, reg::CR4), 0x1FFF_7DFF);
    for bit in [9, 15, 29, 30, 31] {
        let error = what(write(&mut mcu, reg::CR4, 1 << bit).unwrap_err());
        assert_eq!(error, "setting a reserved bit of PWR_CR4", "{bit}");
    }
    mcu.reset(Reset::Software).unwrap();
    mcu.write(RCC_AHB3ENR, Size::Word, PWREN).unwrap();
    assert_eq!(read(&mut mcu, reg::CR4), 0);
}

/// Section 10.10.1: SRAM5PD is bit 12. The model switches no SRAM off in Run
/// mode.
#[test]
fn sram5pd_is_refused() {
    let error = write(&mut u595(), reg::CR1, 1 << 12).unwrap_err();
    assert!(what(error).contains("PWR_CR1 SRAM1PD to SRAM5PD"));
}

/// Sections 10.10.39 and 10.10.40: PWR_PUCRJ and PWR_PDCRJ are for port J,
/// whose pins are PJ0 to PJ11. No package of the STM32U595 has them.
#[test]
fn port_j_has_pulls() {
    let mut mcu = u595();
    for offset in [0x98, 0x9C] {
        write(&mut mcu, offset, 0xFFF).unwrap();
        assert_eq!(read(&mut mcu, offset), 0xFFF);
        assert!(write(&mut mcu, offset, 1 << 12).is_err());
    }
    write(&mut mcu, reg::APCR, APC).unwrap();
}
