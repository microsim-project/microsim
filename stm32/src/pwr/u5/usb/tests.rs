//! Tests of the supply of the OTG_HS on the whole STM32U595: RM0456 rev 7
//! sections 10.4.6, 10.7.12 and 10.10.4. What the OTG_HS does without it is
//! tested there.

use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, elf_parse};

use super::super::tests::{SPIN, pass, read, write};
use super::super::{BOOSTEN, BOOSTRDY, USBBOOSTEN, USBBOOSTRDY, USV, VOSRDY, reg};
use super::*;
use crate::adc::u5::tests::what;
use crate::stm32u595::Standalone;
use crate::testing::crystal_place;
use crate::{Config, Description, Param, stm32u545, stm32u595};

const RCC: u32 = 0x4602_0C00;
const PLL1CFGR: u32 = RCC + 0x28;
const AHB2ENR1: u32 = RCC + 0x8C;
const AHB3ENR: u32 = RCC + 0x94;
const GPIOA: u32 = 0x4202_0000;
/// VOS of range 1.
const RANGE_1: u32 = 0b11 << 16;

/// A chip in range 1, with an HSE of 16 MHz as the source of PLL1 and with the
/// clocks of PWR and port A.
fn chip(device: &'static Description) -> Standalone {
    let config = Config::new(device).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
    crystal_place(&mut mcu, ["PH0", "PH1"], 16_000_000, Time::from_us(100));
    mcu.write(AHB3ENR, Size::Word, 1 << 31 | 1 << 2).unwrap();
    let enabled = mcu.read(AHB2ENR1, Size::Word).unwrap();
    mcu.write(AHB2ENR1, Size::Word, enabled | 1).unwrap();
    let control = mcu.read(RCC, Size::Word).unwrap();
    mcu.write(RCC, Size::Word, control | 1 << 16).unwrap();
    pass(&mut mcu, 1000);
    mcu.write(PLL1CFGR, Size::Word, 3).unwrap();
    write(&mut mcu, reg::VOSR, RANGE_1).unwrap();
    pass(&mut mcu, 100);
    mcu
}

fn u595() -> Standalone {
    chip(stm32u595::device())
}

/// Section 10.10.4: USBPWREN is bit 19, USBBOOSTEN bit 20 and VDD11USBDIS bit
/// 21, and USBBOOSTRDY, bit 13, is read-only. Each booster has its own flag.
#[test]
fn usbboostrdy_follows_usbboosten_alone() {
    let mut mcu = u595();
    let base = RANGE_1 | VOSRDY;
    write(&mut mcu, reg::VOSR, RANGE_1 | USBBOOSTRDY).unwrap();
    assert_eq!(read(&mut mcu, reg::VOSR), base);
    for (enable, ready) in [(USBBOOSTEN, USBBOOSTRDY), (BOOSTEN, BOOSTRDY)] {
        let bits = RANGE_1 | USBPWREN | VDD11USBDIS | enable;
        write(&mut mcu, reg::VOSR, bits).unwrap();
        assert_eq!(read(&mut mcu, reg::VOSR), bits | VOSRDY);
        pass(&mut mcu, 100);
        assert_eq!(read(&mut mcu, reg::VOSR), bits | VOSRDY | ready);
        write(&mut mcu, reg::VOSR, RANGE_1).unwrap();
        assert_eq!(read(&mut mcu, reg::VOSR), base);
    }
}

/// Sections 10.5.4 and 10.10.4: the booster is for ranges 1 and 2, and needs
/// its clock.
#[test]
fn the_booster_needs_range_1_or_2_and_its_clock() {
    let mut mcu = u595();
    let error = write(&mut mcu, reg::VOSR, 0b01 << 16 | USBBOOSTEN).unwrap_err();
    assert!(what(error).contains("the booster in voltage range 3 or 4"));
    // PLL1 without a source.
    mcu.write(PLL1CFGR, Size::Word, 0).unwrap();
    write(&mut mcu, reg::VOSR, RANGE_1 | USBBOOSTEN).unwrap();
    pass(&mut mcu, 1000);
    assert_eq!(read(&mut mcu, reg::VOSR) & USBBOOSTRDY, 0);
}

/// Sections 10.10.1 and 10.10.4, of each bit: "This bit is only available on
/// some devices in the STM32U5 Series."
#[test]
fn a_chip_without_the_otg_hs_has_none_of_the_bits() {
    let mut mcu = chip(stm32u545::device());
    for bit in [USBBOOSTRDY, USBPWREN, USBBOOSTEN, VDD11USBDIS] {
        let error = write(&mut mcu, reg::VOSR, RANGE_1 | bit).unwrap_err();
        assert_eq!(what(error), "setting a reserved bit of PWR_VOSR", "{bit:#x}");
    }
    let error = write(&mut mcu, reg::CR1, FORCE_USBPWR).unwrap_err();
    assert_eq!(what(error), "setting a reserved bit of PWR_CR1");
    write(&mut u595(), reg::CR1, FORCE_USBPWR).unwrap();
}

/// Section 10.7.12: "set first the USV bit in the PWR_SVMCR register, then the
/// USBPWREN and VDD11USBDIS bits in the PWR_VOSR register must be set prior to
/// configure the GPIOs in a mode other than analog". The same in 13.3.16.
#[test]
fn pa11_and_pa12_as_gpios_need_the_supply() {
    const BOTH: u32 = USBPWREN | VDD11USBDIS;
    // The value of MODER after a reset, with an input on `pin`.
    let input = |pin: u32| 0xABFF_FFFF & !(0b11 << (2 * pin));
    for (usv, vosr, pin, is_found) in [
        (USV, BOTH, 11, false),
        (USV, BOTH, 12, false),
        (0, BOTH, 11, true),
        (USV, USBPWREN, 12, true),
        (USV, VDD11USBDIS, 11, true),
        (0, 0, 12, true),
        (0, 0, 10, false),
    ] {
        let mut mcu = u595();
        mcu.sim.allow(FindingKind::UndefinedRegister);
        write(&mut mcu, reg::SVMCR, usv).unwrap();
        write(&mut mcu, reg::VOSR, RANGE_1 | vosr).unwrap();
        mcu.write(GPIOA, Size::Word, input(pin)).unwrap();
        let found = mcu.sim.findings();
        assert_eq!(found.len(), usize::from(is_found), "{usv:#x} {vosr:#x} {pin} {found:?}");
        assert!(found.iter().all(|finding| finding.by.contains("PA11 or PA12 as a GPIO")));
        // Another mode without analog in between is not one more.
        mcu.write(GPIOA, Size::Word, input(pin) | 0b01 << (2 * pin)).unwrap();
        assert_eq!(mcu.sim.findings().len(), usize::from(is_found));
    }
    let mut mcu = chip(stm32u545::device());
    mcu.write(GPIOA, Size::Word, input(11)).unwrap();
    assert!(mcu.sim.findings().is_empty());
}
