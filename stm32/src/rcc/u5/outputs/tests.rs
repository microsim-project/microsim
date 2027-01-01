//! Tests of MCO and LSCO on the whole STM32U545. DS14216 rev 5 tables 27 and
//! 28: PA8 carries MCO on AF0, and PA2 LSCO.

use microsim_core::Fault;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::net::{Drive, Electrical, Level, Square, Wave};
use microsim_core::units::Frequency;

use super::super::backup::{LSEON, LSESYSEN, LSION};
use super::super::pll::{FROM_MSIS, REN};
use super::super::tests::{chip, of, one_wait_state, pass, read, refusal, with, write};
use super::super::{
    HSEBYP, HSEON, HSI16 as SW_HSI16, HSI48ON, HSION, MSIKON, MSIRGSEL, MSISON, PLL1ON, reg,
};
use super::*;
use crate::stm32u545::Standalone;
use crate::testing::crystal_place;
use crate::{Config, Param};

/// RM0456 rev 7 table 6.
const PWR_VOSR: u32 = 0x4602_080C;
const PWR_DBPR: u32 = 0x4602_0828;
const GPIOA: u32 = 0x4202_0000;

/// RCC_CR after reset, with MSIS and MSIK on.
const CR: u32 = 0x35;
const MHZ: u64 = 1_000_000;

/// RCC_CFGR1's MCOSEL and MCOPRE.
pub fn mco(select: u32, pre: u32) -> u32 {
    pre << 28 | select << 24
}

/// `mcu` with port A and PWR clocked, DBP set and PA8 on AF0.
pub fn set_up(mut mcu: Standalone) -> Standalone {
    write(&mut mcu, reg::AHB2ENR1, 1 << 30 | 1).unwrap();
    write(&mut mcu, reg::AHB3ENR, 1 << 31 | 1 << 2).unwrap();
    mcu.write(PWR_DBPR, Size::Word, 1).unwrap();
    let moder = mcu.read(GPIOA, Size::Word).unwrap();
    mcu.write(GPIOA, Size::Word, moder & !(0b11 << 16) | 0b10 << 16).unwrap();
    mcu
}

/// The chip in voltage range 3, with every clock that MCO carries on and ready:
/// the HSE at 8 MHz, and PLL1's output R at 40 MHz.
pub fn with_all_clocks() -> Standalone {
    let mut mcu = set_up(chip());
    crystal_place(&mut mcu, ["PH0", "PH1"], 8 * MHZ, Time::from_us(100));
    crystal_place(&mut mcu, ["PC14", "PC15"], 32_768, Time::from_us(100));
    one_wait_state(&mut mcu);
    mcu.write(PWR_VOSR, Size::Word, 1 << 16).unwrap();
    pass(&mut mcu, Time::from_us(100));
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN).unwrap();
    write(&mut mcu, reg::PLL1DIVR, 3 << 24 | 1 << 16 | 1 << 9 | 39).unwrap();
    write(&mut mcu, reg::CR, CR | HSION | HSI48ON | HSEON | PLL1ON).unwrap();
    write(&mut mcu, reg::BDCR, LSEON | LSION).unwrap();
    pass(&mut mcu, Time::from_us(3_000));
    write(&mut mcu, reg::BDCR, LSEON | LSION | LSESYSEN).unwrap();
    pass(&mut mcu, Time::from_us(100));
    mcu
}

fn wave(mcu: &Standalone, pad: &str) -> Wave {
    mcu.nets().wave(mcu.pad(pad).unwrap())
}

/// The clock on `pad`, if it carries one, as its frequency over its divider.
pub fn clock_on(mcu: &Standalone, pad: &str) -> Option<(u64, u32)> {
    let clock = wave(mcu, pad).clock()?;
    Some((clock.frequency().as_hz(), clock.divider()))
}

/// RM0456 rev 7 section 11.8.6: MCOSEL's values. MSIS and MSIK are at 4 MHz
/// after a reset, and here MSIK is at 1 MHz, range 7.
#[test]
fn mcosel_selects_the_clock_on_pa8() {
    let mut mcu = with_all_clocks();
    write(&mut mcu, reg::ICSCR1, 4 << 28 | 7 << 24 | MSIRGSEL).unwrap();
    for (select, hz) in [
        (SYSCLK, 4 * MHZ),
        (MSIS, 4 * MHZ),
        (HSI16, 16 * MHZ),
        (HSE_OUT, 8 * MHZ),
        (PLL1_R, 40 * MHZ),
        (LSI, 32_000),
        (LSE, 32_768),
        (HSI48, 48 * MHZ),
        (MSIK, MHZ),
    ] {
        write(&mut mcu, reg::CFGR1, mco(select, 0)).unwrap();
        assert_eq!(read(&mut mcu, reg::CFGR1), mco(select, 0));
        pass(&mut mcu, Time::from_us(100));
        assert_eq!(clock_on(&mcu, "PA8"), Some((hz, 1)), "{select:#06b}");
    }
    write(&mut mcu, reg::CFGR1, 0).unwrap();
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(wave(&mcu, "PA8"), Wave::Steady(Level::Unknown));
}

/// RM0456 rev 7 section 11.8.6: MCOPRE divides by 1, 2, 4, 8 or 16, "Others:
/// not allowed", and the values of MCOSEL from 10 on are reserved.
#[test]
fn mcopre_divides_by_up_to_16() {
    let mut mcu = set_up(chip());
    for pre in 0..5 {
        write(&mut mcu, reg::CFGR1, mco(MSIS, pre)).unwrap();
        pass(&mut mcu, Time::from_us(10));
        assert_eq!(clock_on(&mcu, "PA8"), Some((4 * MHZ, 1 << pre)));
    }
    let what = "a reserved value of RCC_CFGR1's MCOPRE";
    assert_eq!(write(&mut mcu, reg::CFGR1, mco(MSIS, 5)), refusal(what));
    let what = "a reserved value of RCC_CFGR1's MCOSEL";
    assert_eq!(write(&mut mcu, reg::CFGR1, mco(10, 0)), refusal(what));
    assert_eq!(read(&mut mcu, reg::CFGR1), mco(MSIS, 4), "a refused write changes nothing");
}

/// RM0456 rev 7 figure 38: MCO takes SYSCLK before the AHB prescaler. It
/// follows SYSCLK to another clock.
#[test]
fn mco_follows_sysclk() {
    let mut mcu = set_up(chip());
    one_wait_state(&mut mcu);
    write(&mut mcu, reg::CFGR1, mco(SYSCLK, 1)).unwrap();
    write(&mut mcu, reg::CFGR2, 0b1001).unwrap();
    pass(&mut mcu, Time::from_us(10));
    assert_eq!(clock_on(&mcu, "PA8"), Some((4 * MHZ, 2)));
    write(&mut mcu, reg::CR, CR | HSION).unwrap();
    pass(&mut mcu, Time::from_us(10));
    write(&mut mcu, reg::CFGR1, mco(SYSCLK, 1) | SW_HSI16).unwrap();
    pass(&mut mcu, Time::from_us(10));
    assert_eq!(clock_on(&mcu, "PA8"), Some((16 * MHZ, 2)));
}

/// With the HSE from a clock on OSC_IN as SYSCLK, MCO has that clock's edges
/// (RM0456 rev 7 section 11.4.1).
#[test]
fn a_bypassed_hse_passes_through_with_its_edges() {
    for select in [SYSCLK, HSE_OUT] {
        let mut mcu = set_up(chip());
        let (rails, net) = (mcu.rails, mcu.pad("PH0").unwrap());
        let mut u2 = mcu.sim.component_build("U2", None).on(rails);
        let driver = u2.driver_add(net, Electrical::PLACEHOLDER);
        let clock = Square::new(Frequency::from_hz(8 * MHZ), Time::from_ns(7));
        mcu.sim.drive(driver, Drive::Clock(clock));
        write(&mut mcu, reg::AHB2ENR1, 1 << 30 | 1 << 7 | 1).unwrap();
        write(&mut mcu, reg::CR, CR | HSEBYP | HSEON).unwrap();
        pass(&mut mcu, Time::from_us(3_000));
        write(&mut mcu, reg::CFGR1, mco(select, 0) | HSE).unwrap();
        pass(&mut mcu, Time::from_us(10));
        let from = mcu.now();
        pass(&mut mcu, Time::from_us(1));
        let changes = mcu.nets().changes_in(mcu.pad("PA8").unwrap(), from..mcu.now());
        let rises: Vec<_> = changes
            .filter(|change| change.to == Level::High && change.time > from)
            .map(|change| change.time.as_ps() % 125_000)
            .collect();
        assert!(rises.len() >= 6);
        assert!(rises.iter().all(|&rise| rise == 7_000), "{rises:?}");
    }
}

/// The manual does not say what MCO carries while its clock is off, so nobody
/// knows its level. Section 11.4.7 of RM0456 rev 7 has LSESYSEN set for MCO on
/// the LSE.
#[test]
fn mco_waits_for_its_clock() {
    let mut mcu = set_up(chip());
    crystal_place(&mut mcu, ["PC14", "PC15"], 32_768, Time::from_us(100));
    let steps = [
        (LSI, reg::BDCR, LSION, 32_000),
        (HSI16, reg::CR, CR | HSION, 16 * MHZ),
        (HSI48, reg::CR, CR | HSION | HSI48ON, 48 * MHZ),
    ];
    for (select, offset, value, hz) in steps {
        write(&mut mcu, reg::CFGR1, mco(select, 1)).unwrap();
        pass(&mut mcu, Time::from_us(100));
        assert_eq!(wave(&mcu, "PA8"), Wave::Steady(Level::Unknown), "{select:#06b}");
        write(&mut mcu, offset, value).unwrap();
        pass(&mut mcu, Time::from_us(400));
        assert_eq!(clock_on(&mcu, "PA8"), Some((hz, 2)), "{select:#06b}");
    }
    write(&mut mcu, reg::CFGR1, mco(LSE, 0)).unwrap();
    write(&mut mcu, reg::BDCR, LSION | LSEON).unwrap();
    pass(&mut mcu, Time::from_us(1_000));
    assert_eq!(wave(&mcu, "PA8"), Wave::Steady(Level::Unknown), "LSESYSEN is clear");
    write(&mut mcu, reg::BDCR, LSION | LSEON | LSESYSEN).unwrap();
    pass(&mut mcu, Time::from_us(100));
    assert_eq!(clock_on(&mcu, "PA8"), Some((32_768, 1)));
}

/// The manual does not say what MCO carries as its clock stops.
#[test]
fn switching_off_a_clock_that_mco_carries_is_refused() {
    let carried = "switching off a clock that MCO carries (RCC_CFGR1 MCOSEL)";
    let mut mcu = with_all_clocks();
    let on = CR | HSION | HSI48ON | HSEON | PLL1ON;
    for (select, bit) in
        [(MSIK, MSIKON), (HSI16, HSION), (HSE_OUT, HSEON), (PLL1_R, PLL1ON), (HSI48, HSI48ON)]
    {
        write(&mut mcu, reg::CFGR1, mco(select, 0)).unwrap();
        assert_eq!(write(&mut mcu, reg::CR, on & !bit), refusal(carried), "{select:#06b}");
    }
    write(&mut mcu, reg::CFGR1, mco(PLL1_R, 0)).unwrap();
    let what = "switching off PLL1's output R while MCO carries it";
    assert_eq!(write(&mut mcu, reg::PLL1CFGR, FROM_MSIS), refusal(what));
    write(&mut mcu, reg::CFGR1, 0).unwrap();
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS).unwrap();
    write(&mut mcu, reg::CFGR1, mco(PLL1_R, 0)).unwrap();
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(wave(&mcu, "PA8"), Wave::Steady(Level::Unknown), "PLL1REN is clear");
    write(&mut mcu, reg::CFGR1, mco(LSI, 0)).unwrap();
    let what = "switching off the LSI while an LPTIM runs from it or MCO carries it";
    assert_eq!(write(&mut mcu, reg::BDCR, LSEON | LSESYSEN), refusal(what));
    write(&mut mcu, reg::CFGR1, mco(LSE, 0)).unwrap();
    let what = "switching off the LSE while a peripheral with it as kernel clock is clocked in \
                RCC, or MCO carries it";
    assert_eq!(write(&mut mcu, reg::BDCR, LSEON | LSION), refusal(what));
    // MSIS, with the HSI16 as SYSCLK.
    let mut mcu = set_up(chip());
    one_wait_state(&mut mcu);
    write(&mut mcu, reg::CR, CR | HSION).unwrap();
    write(&mut mcu, reg::CFGR1, mco(MSIS, 0) | SW_HSI16).unwrap();
    pass(&mut mcu, Time::from_us(10));
    assert_eq!(write(&mut mcu, reg::CR, CR & !MSISON | HSION), refusal(carried));
}

/// The HSI16 needs a wait state of the flash as SYSCLK in voltage range 4, and
/// without it, the write is refused as a whole.
#[test]
fn a_refused_switch_leaves_mco_as_it_was() {
    let mut mcu = set_up(chip());
    write(&mut mcu, reg::CR, CR | HSION).unwrap();
    pass(&mut mcu, Time::from_us(10));
    write(&mut mcu, reg::CFGR1, mco(MSIS, 1)).unwrap();
    write(&mut mcu, reg::CFGR1, mco(MSIK, 0) | SW_HSI16).unwrap_err();
    assert_eq!(read(&mut mcu, reg::CFGR1), mco(MSIS, 1));
}

/// RM0456 rev 7 section 11.3.2: a system reset resets RCC_CFGR1, and
/// the pins.
#[test]
fn a_reset_ends_mco() {
    let mut mcu = set_up(chip());
    write(&mut mcu, reg::CFGR1, mco(MSIS, 0)).unwrap();
    pass(&mut mcu, Time::from_us(10));
    mcu.reset(Reset::Software).unwrap();
    let mut mcu = set_up(mcu);
    assert_eq!(read(&mut mcu, reg::CFGR1), 0);
    assert_eq!(wave(&mcu, "PA8"), Wave::Steady(Level::Unknown));
}

/// A chip's MSI is off by up to 1.5 percent (DS14216 rev 5 table 83), and so is
/// MCO.
#[test]
fn mco_is_off_as_its_clock_is() {
    let mut mcu = set_up(with(Param::Maximum));
    for select in [SYSCLK, MSIS] {
        write(&mut mcu, reg::CFGR1, mco(select, 0)).unwrap();
        pass(&mut mcu, Time::from_us(10));
        let (hz, _) = clock_on(&mcu, "PA8").unwrap();
        assert!((4_059_000..=4_061_000).contains(&hz), "{hz}");
    }
}

/// RM0456 rev 7 section 11.8.49: LSCOSEL selects the LSI at 0 and the LSE at 1,
/// and LSCOEN has it on PA2. Section 13.3.2: it has "priority over the
/// configuration in the standard GPIO registers".
#[test]
fn lsco_puts_the_lsi_or_the_lse_on_pa2() {
    let mut mcu = with_all_clocks();
    let on = LSEON | LSION | LSESYSEN;
    for (select, hz) in [(0, 32_000), (LSCOSEL, 32_768)] {
        write(&mut mcu, reg::BDCR, on | select | LSCOEN).unwrap();
        pass(&mut mcu, Time::from_us(100));
        assert_eq!(clock_on(&mcu, "PA2"), Some((hz, 1)));
    }
    // PA2 as an output, which the port lets go of.
    let moder = mcu.read(GPIOA, Size::Word).unwrap();
    mcu.write(GPIOA, Size::Word, moder & !(0b11 << 4) | 0b01 << 4).unwrap();
    pass(&mut mcu, Time::from_us(100));
    assert_eq!(clock_on(&mcu, "PA2"), Some((32_768, 1)));
    write(&mut mcu, reg::BDCR, on).unwrap();
    pass(&mut mcu, Time::from_us(100));
    assert_eq!(wave(&mcu, "PA2"), Wave::Steady(Level::Low), "the port has it again");
}

/// RM0456 rev 7 section 11.8.49: LSCOSEL and LSCOEN are "reset only by backup
/// domain power-on reset".
#[test]
fn lsco_goes_on_over_a_reset() {
    let mut mcu = with_all_clocks();
    let on = LSEON | LSION | LSESYSEN | LSCOEN | LSCOSEL;
    write(&mut mcu, reg::BDCR, on).unwrap();
    pass(&mut mcu, Time::from_us(100));
    mcu.reset(Reset::Software).unwrap();
    pass(&mut mcu, Time::from_us(100));
    assert_eq!(clock_on(&mcu, "PA2"), Some((32_768, 1)));
    assert_eq!(read(&mut mcu, reg::BDCR) & on, on);
    mcu.reset(Reset::PowerOn).unwrap();
    pass(&mut mcu, Time::from_us(100));
    assert_eq!(clock_on(&mcu, "PA2"), None);
    assert_eq!(read(&mut mcu, reg::BDCR), 0);
}

/// Section 11.8.49 leaves LSCOEN and LSCOSEL out of a backup domain reset, but
/// the reset clears LSION.
#[test]
fn a_backup_domain_reset_keeps_lscosel() {
    let mut mcu = set_up(chip());
    write(&mut mcu, reg::BDCR, LSION | LSCOSEL).unwrap();
    write(&mut mcu, reg::BDCR, LSION | LSCOSEL | 1 << 16).unwrap();
    assert_eq!(read(&mut mcu, reg::BDCR) & !(1 << 27), LSCOSEL | 1 << 16);
}

/// The manual does not say what LSCO carries while its clock is off, and has
/// the LSE need LSESYSRDY (RM0456 rev 7 section 11.4.7).
#[test]
fn lsco_of_a_clock_that_is_off_is_refused() {
    let what = "the clock output LSCO (RCC_BDCR LSCOEN) of the LSI while it is off, or of the \
                LSE without LSESYSRDY";
    let refused = |mcu: &mut Standalone, value| -> bool {
        let result: Result<(), Fault> = write(mcu, reg::BDCR, value);
        result == refusal(what)
    };
    let mut mcu = set_up(chip());
    assert!(refused(&mut mcu, LSCOEN));
    assert!(refused(&mut mcu, LSCOEN | LSCOSEL));
    let mut mcu = with_all_clocks();
    let on = LSEON | LSION | LSESYSEN | LSCOEN;
    write(&mut mcu, reg::BDCR, on).unwrap();
    assert!(refused(&mut mcu, on & !LSION));
    write(&mut mcu, reg::BDCR, on | LSCOSEL).unwrap();
    assert!(refused(&mut mcu, on & !LSESYSEN | LSCOSEL));
    assert!(refused(&mut mcu, on & !LSEON | LSCOSEL));
    write(&mut mcu, reg::BDCR, on & !LSION | LSCOSEL).unwrap();
}

/// RM0456 rev 7 sections 11.8.30 and 11.8.47: OTGHSPHYEN is bit 15 of
/// RCC_AHB2ENR1 and off after a reset, and OTGHSSEL is bits 31 and 30 of
/// RCC_CCIPR2. Which clock that selects is a test of the OTG_HS.
#[test]
fn otghsphyen_gates_the_clock_of_the_phy() {
    let mut mcu = of(Config::new(crate::stm32u595::device()).skip_start_up());
    crystal_place(&mut mcu, ["PH0", "PH1"], 16 * MHZ, Time::from_us(100));
    write(&mut mcu, reg::CR, CR | HSEON).unwrap();
    pass(&mut mcu, Time::from_ms(1));
    let net = mcu.nets().find(mco::OTG_HS_PHY).unwrap();
    let clock = |mcu: &Standalone| {
        let clock = mcu.nets().wave(net).clock()?;
        Some((clock.frequency().as_hz(), clock.divider()))
    };
    let enabled = read(&mut mcu, reg::AHB2ENR1);
    assert_eq!((enabled & 1 << 15, clock(&mcu)), (0, None));
    write(&mut mcu, reg::AHB2ENR1, enabled | 1 << 15).unwrap();
    assert_eq!(read(&mut mcu, reg::AHB2ENR1), enabled | 1 << 15);
    assert_eq!(clock(&mcu), Some((16 * MHZ, 1)));
    write(&mut mcu, reg::CCIPR2, 0b10 << 30).unwrap();
    assert_eq!(clock(&mcu), Some((16 * MHZ, 2)));
    write(&mut mcu, reg::AHB2ENR1, enabled).unwrap();
    assert_eq!(clock(&mcu), None);
    // A chip without the OTG_HS has neither.
    let mut mcu = chip();
    assert!(write(&mut mcu, reg::AHB2ENR1, enabled | 1 << 15).is_err());
    assert!(write(&mut mcu, reg::CCIPR2, 0b10 << 30).is_err());
}
