//! Tests of PLL1 and the booster on the STM32U545, on the whole chip: RM0456
//! rev 7 chapters 10 and 11 and DS14216 rev 5.

use microsim_core::Fault;
use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;

use super::pll::{FRACEN, FROM_HSI16, FROM_MSIS, PEN, REN};
use super::tests::{assert_khz, chip, pass, read, refusal, refusal_of, with, write};
use super::*;
use crate::Param;
use crate::clocks::TOO_FAST;
use crate::stm32u545::Standalone;

/// RM0456 rev 7 table 6.
const FLASH_ACR: u32 = 0x4002_2000;
const PWR_VOSR: u32 = 0x4602_080C;

// PWR_VOSR, section 10.10.4.
const BOOSTRDY: u32 = 1 << 14;
const VOSRDY: u32 = 1 << 15;
const BOOSTEN: u32 = 1 << 18;

/// PLL1RGE for an input of 8 to 16 MHz, section 11.8.9.
const RGE_HIGH: u32 = 0b11 << 2;
/// RCC_CR after reset, with MSIS and MSIK on.
const CR: u32 = 0x35;

/// VOS of voltage range `range`.
fn vos(range: u32) -> u32 {
    (4 - range) << 16
}

/// RCC_PLL1DIVR with a factor of `n`, an R of `r`, and P and Q as after reset.
fn divr(n: u32, r: u32) -> u32 {
    (r - 1) << 24 | 1 << 16 | 1 << 9 | (n - 1)
}

fn write_vosr(mcu: &mut Standalone, value: u32) -> Result<(), Fault> {
    mcu.write(PWR_VOSR, Size::Word, value)
}

/// `mcu`, with PWR on.
fn powered(mut mcu: Standalone) -> Standalone {
    write(&mut mcu, reg::AHB3ENR, 1 << 31 | 1 << 2).unwrap();
    mcu
}

/// `mcu` in voltage range 1 with the booster on, if `booster`, from MSIS at
/// 4 MHz, and with the flash's wait states for 160 MHz.
fn prepare(mcu: Standalone, booster: bool) -> Standalone {
    let mut mcu = powered(mcu);
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN).unwrap();
    write(&mut mcu, reg::PLL1DIVR, divr(80, 2)).unwrap();
    let booster = if booster { BOOSTEN } else { 0 };
    write_vosr(&mut mcu, vos(1) | booster).unwrap();
    pass(&mut mcu, Time::from_us(100));
    mcu.write(FLASH_ACR, Size::Word, 4).unwrap();
    mcu
}

/// The chip at 160 MHz, on PLL1 from MSIS.
pub fn at_160_mhz() -> Standalone {
    to_160_mhz(chip())
}

/// `mcu`, as after a reset, at 160 MHz.
pub fn to_160_mhz(mcu: Standalone) -> Standalone {
    let mut mcu = prepare(mcu, true);
    write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
    write(&mut mcu, reg::CFGR1, PLL1).unwrap();
    pass(&mut mcu, Time::from_us(60));
    assert_eq!(read(&mut mcu, reg::CFGR1), PLL1 << 2 | PLL1);
    mcu
}

/// RM0456 rev 7 section 10.5.4 has the sequence, and section 11.4.6 the
/// frequency: 4 MHz × 80 / 2.
#[test]
fn pll1_takes_the_chip_to_160_mhz() {
    let mut mcu = at_160_mhz();
    assert_khz(&mut mcu, 160_000);
}

/// RM0456 rev 7 section 11.4.6: 16 MHz / 2 × 27 / 2, in range 2, which has 110
/// MHz (section 10.5.4).
#[test]
fn pll1_runs_from_the_hsi16_too() {
    let mut mcu = powered(chip());
    write(&mut mcu, reg::CR, CR | HSION).unwrap();
    pass(&mut mcu, Time::from_us(10));
    write(&mut mcu, reg::PLL1CFGR, FROM_HSI16 | 1 << 8 | 1 << 12 | REN).unwrap();
    write(&mut mcu, reg::PLL1DIVR, divr(27, 2)).unwrap();
    write_vosr(&mut mcu, vos(2) | BOOSTEN).unwrap();
    pass(&mut mcu, Time::from_us(100));
    mcu.write(FLASH_ACR, Size::Word, 3).unwrap();
    write(&mut mcu, reg::CR, CR | HSION | PLL1ON).unwrap();
    pass(&mut mcu, Time::from_us(60));
    write(&mut mcu, reg::CFGR1, PLL1).unwrap();
    assert_khz(&mut mcu, 108_000);
}

/// RM0456 rev 7 section 10.10.4: only above 55 MHz does SYSCLK need the
/// booster. Table 115: range 3 has PLL outputs of up to 55 MHz.
#[test]
fn pll1_needs_no_booster_up_to_55_mhz() {
    let mut mcu = powered(chip());
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN).unwrap();
    write(&mut mcu, reg::PLL1DIVR, divr(55, 4)).unwrap();
    write_vosr(&mut mcu, vos(3)).unwrap();
    pass(&mut mcu, Time::from_us(100));
    mcu.write(FLASH_ACR, Size::Word, 2).unwrap();
    write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
    pass(&mut mcu, Time::from_us(60));
    write(&mut mcu, reg::CFGR1, PLL1).unwrap();
    assert_khz(&mut mcu, 55_000);
}

/// DS14216 rev 5 table 87: tLOCK, in integer mode, is 25 µs, and at most 50.
/// Section 11.8.19: PLL1RDYF is set "when the PLL1 locks and PLL1RDYIE is set".
#[test]
fn pll1_is_ready_after_tlock() {
    for (param, lock) in [(Param::Typical, 25), (Param::Maximum, 50)] {
        let mut mcu = prepare(with(param), true);
        write(&mut mcu, reg::CIER, PLL1RDYF).unwrap();
        write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
        pass(&mut mcu, Time::from_us(lock - 1));
        assert_eq!(read(&mut mcu, reg::CR), CR | PLL1ON);
        assert_eq!(read(&mut mcu, reg::CIFR), 0);
        pass(&mut mcu, Time::from_us(2));
        assert_eq!(read(&mut mcu, reg::CR), CR | PLL1ON | PLL1RDY);
        assert_eq!(read(&mut mcu, reg::CIFR), PLL1RDYF);
    }
}

/// RM0456 rev 7 sections 10.5.4 and 11.4.6: each step on the way to 160 MHz
/// that firmware may leave out or get in the wrong order.
#[test]
fn a_step_left_out_on_the_way_to_160_mhz_is_refused() {
    // Voltage range 1.
    let mut mcu = powered(chip());
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN).unwrap();
    write(&mut mcu, reg::PLL1DIVR, divr(80, 2)).unwrap();
    let range_4 = "PLL1 in voltage range 4 (RM0456 rev 7 table 115)";
    assert_eq!(write(&mut mcu, reg::CR, CR | PLL1ON), refusal(range_4));
    // The wait until the voltage is there.
    write_vosr(&mut mcu, vos(1) | BOOSTEN).unwrap();
    assert_eq!(write(&mut mcu, reg::CR, CR | PLL1ON), refusal(range_4));

    // The booster.
    let mut mcu = prepare(chip(), false);
    write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
    pass(&mut mcu, Time::from_us(60));
    let booster = "SYSCLK above 55 MHz without the booster ready (RM0456 rev 7 section 10.10.4)";
    assert_eq!(write(&mut mcu, reg::CFGR1, PLL1), refusal(booster));
    // The wait until it is ready.
    write_vosr(&mut mcu, vos(1) | BOOSTEN).unwrap();
    assert_eq!(write(&mut mcu, reg::CFGR1, PLL1), refusal(booster));
    // The AHB prescaler does not slow SYSCLK.
    write(&mut mcu, reg::CFGR2, 0b1011).unwrap();
    assert_eq!(write(&mut mcu, reg::CFGR1, PLL1), refusal(booster));

    // The flash's wait states.
    let mut mcu = prepare(chip(), true);
    mcu.write(FLASH_ACR, Size::Word, 3).unwrap();
    write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
    pass(&mut mcu, Time::from_us(60));
    assert_eq!(write(&mut mcu, reg::CFGR1, PLL1), refusal(TOO_FAST));

    // PLL1's source, its being ready, and PLL1's output R.
    let mut mcu = prepare(chip(), false);
    write(&mut mcu, reg::PLL1CFGR, 0).unwrap();
    let source = "PLL1 without a source (RCC_PLL1CFGR PLL1SRC)";
    assert_eq!(write(&mut mcu, reg::CR, CR | PLL1ON), refusal(source));
    write(&mut mcu, reg::PLL1CFGR, FROM_HSI16 | RGE_HIGH).unwrap();
    write(&mut mcu, reg::PLL1DIVR, divr(20, 2)).unwrap();
    write(&mut mcu, reg::CR, CR | HSION).unwrap();
    let ready = "PLL1 on a source that is not ready (RM0456 rev 7 section 11.4.6)";
    assert_eq!(write(&mut mcu, reg::CR, CR | HSION | PLL1ON), refusal(ready));
    pass(&mut mcu, Time::from_us(10));
    write(&mut mcu, reg::CR, CR | HSION | PLL1ON).unwrap();
    pass(&mut mcu, Time::from_us(60));
    let output = "PLL1 as SYSCLK with its output R off (RCC_PLL1CFGR PLL1REN)";
    assert_eq!(write(&mut mcu, reg::CFGR1, PLL1), refusal(output));
}

/// RM0456 rev 7 section 11.4.9: a clock used "directly or through the PLL as a
/// system clock" cannot be stopped. Section 11.4.6: "The following PLLx
/// parameters cannot be changed once the PLLx is enabled". Section 11.8.9: the
/// output R "can be cleared only when the PLL1 is not used as SYSCLK".
#[test]
fn pll1_and_its_source_stay_as_they_are_while_it_runs() {
    let settings = "a change of PLL1's settings while it is on (RM0456 rev 7 section 11.4.6)";
    let mut mcu = at_160_mhz();
    for (offset, value, what) in [
        (reg::CR, CR, "switching a clock off that is SYSCLK or is asked to be"),
        (reg::CR, MSIKON | PLL1ON, "switching off the source of PLL1 or the booster while it runs"),
        (
            reg::ICSCR1,
            0x5400_0000 | MSIRGSEL,
            "a change of the range of MSIS while PLL1 or the booster runs from it",
        ),
        (reg::PLL1DIVR, divr(79, 2), settings),
        (reg::PLL1CFGR, FROM_MSIS | REN | 1 << 8, settings),
        (reg::PLL1CFGR, FROM_HSI16 | REN, settings),
        (
            reg::PLL1CFGR,
            FROM_MSIS,
            "switching off PLL1's output R while it is SYSCLK or is asked to be",
        ),
    ] {
        assert_eq!(write(&mut mcu, offset, value), refusal(what), "{offset:#x} {value:#x}");
    }
    // The other outputs may change, and the fraction of 0 may be latched.
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN | PEN | FRACEN).unwrap();
    assert_khz(&mut mcu, 160_000);
}

/// RM0456 rev 7 section 10.5.4: the frequency comes down before the booster
/// goes off and the voltage falls.
#[test]
fn the_booster_and_the_range_stay_while_sysclk_needs_them() {
    let mut mcu = at_160_mhz();
    let booster = "clearing PWR_VOSR's BOOSTEN while SYSCLK is above 55 MHz";
    assert_eq!(write_vosr(&mut mcu, vos(1)), refusal_of("PWR", booster));
    let output = "an output of PLL1 too fast for the voltage range (DS14216 rev 5 table 87)";
    assert_eq!(write_vosr(&mut mcu, vos(2) | BOOSTEN), refusal_of("PWR", output));
    write(&mut mcu, reg::CFGR1, MSIS).unwrap();
    write(&mut mcu, reg::CR, CR).unwrap();
    assert_eq!(read(&mut mcu, reg::CR), CR, "PLL1RDY is clear");
    write_vosr(&mut mcu, vos(4)).unwrap();
    mcu.write(FLASH_ACR, Size::Word, 0).unwrap();
    assert_khz(&mut mcu, 4_000);
}

/// RM0456 rev 7 section 10.5.4: the booster needs PLL1's source, selected, on
/// and divided by PLL1MBOOST to 4 to 16 MHz. Section 11.8.9: PLL1MBOOST changes
/// only while the booster is off.
#[test]
fn the_booster_needs_its_clock() {
    let boost = vos(1) | BOOSTEN;
    let mut mcu = powered(chip());
    let source = "the booster without a source of PLL1 (RCC_PLL1CFGR PLL1SRC)";
    assert_eq!(write_vosr(&mut mcu, boost), refusal_of("PWR", source));
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | 1 << 12).unwrap();
    let clock = "a booster clock outside 4 to 16 MHz (RCC_PLL1CFGR PLL1MBOOST, RM0456 rev 7 \
                 section 10.5.4)";
    assert_eq!(write_vosr(&mut mcu, boost), refusal_of("PWR", clock));
    write(&mut mcu, reg::PLL1CFGR, FROM_HSI16).unwrap();
    assert_eq!(write_vosr(&mut mcu, boost), refusal_of("PWR", source), "the HSI16 is off");
    write(&mut mcu, reg::CR, CR | HSION).unwrap();
    let ready = "the booster on a source of PLL1 that is not ready";
    assert_eq!(write_vosr(&mut mcu, boost), refusal_of("PWR", ready));
    pass(&mut mcu, Time::from_us(10));
    write_vosr(&mut mcu, boost).unwrap();
    let change = "a change of the booster's clock while the booster is on";
    assert_eq!(write(&mut mcu, reg::PLL1CFGR, FROM_HSI16 | 1 << 12), refusal(change));
    let stop = "switching off the source of PLL1 or the booster while it runs";
    assert_eq!(write(&mut mcu, reg::CR, CR), refusal(stop));
}

/// RM0456 rev 7 section 10.10.4: BOOSTRDY is set "when the power booster
/// startup time is reached". Section 10.5.4 has the booster set after the
/// voltage is there, or together with VOS.
#[test]
fn boostrdy_follows_vosrdy() {
    let mut mcu = powered(chip());
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS).unwrap();
    write_vosr(&mut mcu, vos(1) | BOOSTEN).unwrap();
    let mut read = |us| {
        pass(&mut mcu, Time::from_us(us));
        mcu.read(PWR_VOSR, Size::Word).unwrap() & (VOSRDY | BOOSTRDY)
    };
    assert_eq!(read(40), 0);
    assert_eq!(read(5), VOSRDY);
    assert_eq!(read(20), VOSRDY | BOOSTRDY);
}

/// RM0456 rev 7 sections 10.10.4, 11.4.9, 11.8.1, 11.8.9 and 11.8.12.
#[test]
fn a_reset_goes_back_to_the_msis_without_pll1_and_the_booster() {
    let mut mcu = at_160_mhz();
    mcu.reset(Reset::Software).unwrap();
    assert_eq!(read(&mut mcu, reg::CR), CR);
    assert_eq!(read(&mut mcu, reg::CFGR1), 0);
    assert_eq!(read(&mut mcu, reg::PLL1CFGR), 0);
    assert_eq!(read(&mut mcu, reg::PLL1DIVR), 0x0101_0280);
    let mut mcu = powered(mcu);
    assert_eq!(mcu.read(PWR_VOSR, Size::Word), Ok(VOSRDY));
    let source = "the booster without a source of PLL1 (RCC_PLL1CFGR PLL1SRC)";
    assert_eq!(write_vosr(&mut mcu, vos(1) | BOOSTEN), refusal_of("PWR", source));
}
