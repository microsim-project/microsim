//! What PWR has more on the STM32U575 and STM32U585: RM0456 rev 7 section
//! 10.10.

use microsim_core::sim::net::Level;

use super::*;
use crate::adc::u5::tests::what;
use crate::stm32u585;

/// The chip with TrustZone on or not, and PWR's clock.
fn of(trustzone: u32) -> Standalone {
    let config = Config::new(stm32u585::device()).option("TZEN", trustzone);
    let config = config.params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
    mcu.write(RCC_AHB3ENR, Size::Word, PWREN).unwrap();
    mcu
}

/// Sections 10.10.31, 10.10.32, 10.10.37 and 10.10.38: PWR_PUCRF, PWR_PDCRF,
/// PWR_PUCRI and PWR_PDCRI pull the pins of the ports F and I while APC is set.
/// Port I has the pins 0 to 7.
#[test]
fn the_ports_f_and_i_have_pulls() {
    let registers = [0x78, 0x7C, 0x90, 0x94];
    let mut mcu = of(0);
    for offset in registers {
        assert_eq!(read(&mut mcu, offset), 0, "{offset:#x}");
    }
    for (offset, value) in registers.into_iter().zip([1 << 15, 1 << 3, 1 << 7, 1]) {
        write(&mut mcu, offset, value).unwrap();
        assert_eq!(read(&mut mcu, offset), value, "{offset:#x}");
    }
    let levels = |mcu: &Standalone| {
        ["PF15", "PF3", "PI7", "PI0"].map(|pad| mcu.nets().level(mcu.pad(pad).unwrap()))
    };
    assert_eq!(levels(&mcu), [Level::Floating; 4]);
    write(&mut mcu, reg::APCR, APC).unwrap();
    pass(&mut mcu, 1);
    assert_eq!(levels(&mcu), [Level::High, Level::Low, Level::High, Level::Low]);
    assert!(write(&mut mcu, 0x90, 1 << 8).is_err());
}

/// Section 10.10.1: SRAM3PD is bit 10. The model switches no SRAM off in Run
/// mode.
#[test]
fn sram3pd_is_refused() {
    let error = write(&mut of(0), reg::CR1, 1 << 10).unwrap_err();
    assert!(what(error).contains("PWR_CR1 SRAM1PD to SRAM4PD"));
}

/// Section 10.10.12: PWR_UCPDR is 0 after a reset and "not affected when
/// exiting Standby mode". UCPD_STBY is for a UCPD1 with a setup,
/// which the model does not have.
#[test]
fn ucpdr_keeps_ucpd_dbdis() {
    let mut mcu = of(0);
    assert_eq!(read(&mut mcu, reg::UCPDR), 0);
    write(&mut mcu, reg::UCPDR, 1).unwrap();
    assert_eq!(read(&mut mcu, reg::UCPDR), 1);
    let refused = what(write(&mut mcu, reg::UCPDR, 2).unwrap_err());
    assert!(refused.contains("UCPD_STBY"), "{refused}");
    let refused = what(write(&mut mcu, reg::UCPDR, 4).unwrap_err());
    assert_eq!(refused, "setting a reserved bit of PWR_UCPDR");
    for (reset, expected) in [(Reset::Standby, 1), (Reset::Software, 0)] {
        mcu.reset(reset).unwrap();
        pass(&mut mcu, 2_000);
        mcu.write(RCC_AHB3ENR, Size::Word, PWREN).unwrap();
        assert_eq!(read(&mut mcu, reg::UCPDR), expected, "{reset:?}");
    }
}
