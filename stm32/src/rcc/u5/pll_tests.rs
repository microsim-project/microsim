//! Tests of PLL1 and the booster on the STM32U545, on the whole chip: RM0456
//! rev 7 chapters 10 and 11 and DS14216 rev 5.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::sim::Time;
use microsim_core::{Component, ComponentFault, Fault, FindingKind};

use super::pll::{FRACEN, FROM_HSI16, FROM_MSIS, PEN, QEN, REN};
use super::tests::{assert_khz, chip, of, pass, read, refusal, refusal_of, with, write};
use super::*;
use crate::clocks::TOO_FAST;
use crate::stm32u545::{PART, Standalone};
use crate::{Config, Param};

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

fn vosr_write(mcu: &mut Standalone, value: u32) -> Result<(), Fault> {
    mcu.write(PWR_VOSR, Size::Word, value)
}

/// SYSCLK above 55 MHz without the booster.
fn no_booster<T>(mcu: &Standalone) -> Result<T, Fault> {
    let by = "SYSCLK above 55 MHz without the booster ready (PWR_VOSR BOOSTEN and BOOSTRDY)";
    let (kind, net, time) = (FindingKind::SpeedGrade, None, mcu.now());
    let component = Component { reference: "U1".into(), value: Some(PART.into()) };
    Err(Fault::Component { component, fault: ComponentFault::Finding { kind, net, time, by } })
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
    vosr_write(&mut mcu, vos(1) | booster).unwrap();
    pass(&mut mcu, Time::from_us(100));
    mcu.write(FLASH_ACR, Size::Word, 4).unwrap();
    mcu
}

/// The chip at 160 MHz, on PLL1 from MSIS.
pub fn at_160_mhz() -> Standalone {
    to_160_mhz(chip())
}

/// `mcu`, as after a reset, at 160 MHz. An STM32U595, which has a DPRE, gets
/// there by way of 80 MHz.
pub fn to_160_mhz(mcu: Standalone) -> Standalone {
    let mut mcu = prepare(mcu, true);
    let cfgr2 = read(&mut mcu, reg::CFGR2);
    let in_steps = cfgr2 & DPRE != 0;
    if in_steps {
        write(&mut mcu, reg::CFGR2, cfgr2 | 0b1000).unwrap();
    }
    write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
    write(&mut mcu, reg::CFGR1, PLL1).unwrap();
    pass(&mut mcu, Time::from_us(60));
    if in_steps {
        write(&mut mcu, reg::CFGR2, cfgr2).unwrap();
    }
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

/// RM0456 rev 7 section 10.5.4: "the maximum system frequency increase or
/// decrease in the VOS range 1 is 80 MHz", on the STM32U59x and STM32U5Ax. HPRE
/// takes a larger step in two, with 5 µs between them.
#[test]
fn hclk_changes_by_80_mhz_at_once_on_the_u595() {
    const WHOLE: u32 = 0b0000;
    const HALF: u32 = 0b1000;
    const QUARTER: u32 = 0b1001;
    let (u585, u595) = (crate::stm32u585::device(), crate::stm32u595::device());
    let typical = |device| Config::new(device).params(Param::Typical).skip_start_up();
    for (device, steps, wait, is_finding) in [
        (u595, &[WHOLE][..], 6, true),
        (u595, &[HALF, WHOLE], 6, false),
        (u595, &[HALF, WHOLE], 1, true),
        (u595, &[HALF, WHOLE, HALF, QUARTER], 6, false),
        (u595, &[HALF, WHOLE, QUARTER], 6, true),
        (u585, &[WHOLE], 6, false),
    ] {
        let mut mcu = prepare(of(typical(device)), true);
        mcu.sim.allow(FindingKind::SpeedGrade);
        let others = read(&mut mcu, reg::CFGR2);
        write(&mut mcu, reg::CFGR2, others | QUARTER).unwrap();
        write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
        write(&mut mcu, reg::CFGR1, PLL1).unwrap();
        pass(&mut mcu, Time::from_us(60));
        assert_khz(&mut mcu, 40_000);
        for hpre in steps {
            write(&mut mcu, reg::CFGR2, others | hpre).unwrap();
            pass(&mut mcu, Time::from_us(wait));
        }
        let findings = mcu.sim.findings();
        let is_found = findings.iter().any(|finding| finding.by.contains("80 MHz"));
        assert_eq!(is_found, is_finding, "{steps:?} {wait} µs");
    }
    // From 4 to 160 MHz.
    let mut mcu = prepare(of(typical(u595)), true);
    write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
    write(&mut mcu, reg::CFGR1, PLL1).unwrap();
    let error = mcu.advance_to(mcu.now() + Time::from_us(60)).unwrap_err().to_string();
    assert!(error.contains("80 MHz"), "{error}");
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
    vosr_write(&mut mcu, vos(2) | BOOSTEN).unwrap();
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
    vosr_write(&mut mcu, vos(3)).unwrap();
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
    vosr_write(&mut mcu, vos(1) | BOOSTEN).unwrap();
    assert_eq!(write(&mut mcu, reg::CR, CR | PLL1ON), refusal(range_4));

    // The booster, and the wait until it is ready. The AHB prescaler does not
    // slow SYSCLK.
    for (vosr, hpre) in [(vos(1), 0), (vos(1) | BOOSTEN, 0), (vos(1), 0b1011)] {
        let mut mcu = prepare(chip(), false);
        write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
        pass(&mut mcu, Time::from_us(60));
        write(&mut mcu, reg::CFGR2, hpre).unwrap();
        vosr_write(&mut mcu, vosr).unwrap();
        assert_eq!(write(&mut mcu, reg::CFGR1, PLL1), no_booster(&mcu));
    }

    // The flash's wait states.
    let mut mcu = prepare(chip(), true);
    mcu.write(FLASH_ACR, Size::Word, 3).unwrap();
    write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
    pass(&mut mcu, Time::from_us(60));
    assert_eq!(write(&mut mcu, reg::CFGR1, PLL1), refusal(TOO_FAST));

    // PLL1's source, its being ready, and PLL1's output R.
    let mut mcu = prepare(chip(), false);
    write(&mut mcu, reg::PLL1CFGR, 0).unwrap();
    let source = "PLL1 without a source (RCC_PLLxCFGR PLLxSRC)";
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
        (
            reg::ICSCR1,
            0x5400_0000 | MSIRGSEL,
            "a change of the range of MSIS while a PLL or the booster runs from it",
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
    let cr = read(&mut mcu, reg::CR);
    write(&mut mcu, reg::CR, MSIKON).unwrap();
    assert_eq!(read(&mut mcu, reg::CR), cr, "MSISON and PLL1ON stay set");
    // The other outputs may change, and the fraction of 0 may be latched.
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN | PEN | FRACEN).unwrap();
    assert_khz(&mut mcu, 160_000);
}

/// RM0456 rev 7 section 10.5.4: the frequency comes down before the booster
/// goes off and the voltage falls.
#[test]
fn the_booster_and_the_range_stay_while_sysclk_needs_them() {
    let mut mcu = at_160_mhz();
    assert_eq!(vosr_write(&mut mcu, vos(1)), no_booster(&mcu));
    let mut mcu = at_160_mhz();
    let output = "an output of PLL1 too fast for the voltage range (DS14216 rev 5 table 87)";
    assert_eq!(vosr_write(&mut mcu, vos(2) | BOOSTEN), refusal_of("PWR", output));
    write(&mut mcu, reg::CFGR1, MSIS).unwrap();
    write(&mut mcu, reg::CR, CR).unwrap();
    assert_eq!(read(&mut mcu, reg::CR), CR, "PLL1RDY is clear");
    vosr_write(&mut mcu, vos(4)).unwrap();
    mcu.write(FLASH_ACR, Size::Word, 0).unwrap();
    assert_khz(&mut mcu, 4_000);
}

/// Most of ST's examples for the low-layer drivers run at 160 MHz without the
/// booster.
#[test]
fn a_test_can_allow_160_mhz_without_the_booster() {
    let mut mcu = prepare(chip(), false);
    mcu.sim.allow(FindingKind::SpeedGrade);
    write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
    pass(&mut mcu, Time::from_us(60));
    write(&mut mcu, reg::CFGR1, PLL1).unwrap();
    assert_khz(&mut mcu, 160_000);
    write(&mut mcu, reg::CFGR2, 0b1000).unwrap();
    assert_eq!(mcu.sim.findings().len(), 1, "once for a change of SYSCLK");
}

/// RM0456 rev 7 section 10.5.4: the booster needs PLL1's source, selected, on
/// and divided by PLL1MBOOST to 4 to 16 MHz. Until then it is not ready.
/// Section 11.8.9: PLL1MBOOST changes only while the booster is off.
#[test]
fn the_booster_needs_its_clock() {
    let boost = vos(1) | BOOSTEN;
    let ready = |mcu: &mut Standalone, us| {
        pass(mcu, Time::from_us(us));
        mcu.read(PWR_VOSR, Size::Word).unwrap() & BOOSTRDY != 0
    };
    let mut mcu = powered(chip());
    vosr_write(&mut mcu, boost).unwrap();
    assert!(!ready(&mut mcu, 1_000), "without a source");
    vosr_write(&mut mcu, vos(1)).unwrap();
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | 1 << 12).unwrap();
    let clock = "a booster clock outside 4 to 16 MHz (RCC_PLL1CFGR PLL1MBOOST, RM0456 rev 7 \
                 section 10.5.4)";
    assert_eq!(vosr_write(&mut mcu, boost), refusal_of("PWR", clock));
    write(&mut mcu, reg::PLL1CFGR, FROM_HSI16).unwrap();
    vosr_write(&mut mcu, boost).unwrap();
    assert!(!ready(&mut mcu, 1_000), "the HSI16 is off");
    write(&mut mcu, reg::CR, CR | HSION).unwrap();
    assert!(!ready(&mut mcu, 10), "it starts once the HSI16 runs");
    assert!(ready(&mut mcu, 20));
    let change = "a change of the booster's clock while the booster is on";
    assert_eq!(write(&mut mcu, reg::PLL1CFGR, FROM_HSI16 | 1 << 12), refusal(change));
    let stop = "switching off the source of a PLL or the booster while it runs";
    assert_eq!(write(&mut mcu, reg::CR, CR), refusal(stop));
}

/// RM0456 rev 7 section 10.10.4: BOOSTRDY is set "when the power booster
/// startup time is reached". Section 10.5.4 has the booster set after the
/// voltage is there, or together with VOS.
#[test]
fn boostrdy_follows_vosrdy() {
    let mut mcu = powered(chip());
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS).unwrap();
    vosr_write(&mut mcu, vos(1) | BOOSTEN).unwrap();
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
    vosr_write(&mut mcu, vos(1) | BOOSTEN).unwrap();
    pass(&mut mcu, Time::from_us(1_000));
    assert_eq!(mcu.read(PWR_VOSR, Size::Word), Ok(vos(1) | BOOSTEN | VOSRDY), "no clock");
}

/// The chip in voltage range 3, with two of the flash's wait states and PLL1's
/// registers set for 40 MHz: 4 MHz x 40 / 4.
fn at_range_3(param: Param) -> Standalone {
    let mut mcu = powered(with(param));
    vosr_write(&mut mcu, vos(3)).unwrap();
    pass(&mut mcu, Time::from_us(100));
    mcu.write(FLASH_ACR, Size::Word, 2).unwrap();
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN).unwrap();
    write(&mut mcu, reg::PLL1DIVR, divr(40, 4)).unwrap();
    mcu
}

/// RM0456 rev 7 section 11.4.6: PLLxFRACEN latches PLLxFRACN as it goes from 0
/// to 1, before PLL1 starts or "on-the-fly". "The old PLLxFRACN value is kept
/// used until the new value is activated". The VCO runs at 4 MHz x (40 +
/// PLL1FRACN / 8192), so at 40.5 it gives 162 MHz / 4.
#[test]
fn pll1_takes_a_fraction_as_pll1fracen_is_set() {
    let mut mcu = at_range_3(Param::Typical);
    write(&mut mcu, reg::PLL1FRACR, 4096 << 3).unwrap();
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN | FRACEN).unwrap();
    write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
    write(&mut mcu, reg::CFGR1, PLL1).unwrap();
    pass(&mut mcu, Time::from_us(60));
    assert_khz(&mut mcu, 40_500);
    // The next value, by the steps of figure 42.
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN).unwrap();
    let early = "a change of PLL1's fraction within three periods of its input after PLLxFRACEN is \
                 cleared (RM0456 rev 7 section 11.4.6)";
    assert_eq!(write(&mut mcu, reg::PLL1FRACR, 6144 << 3), refusal(early));
    pass(&mut mcu, Time::from_us(1));
    write(&mut mcu, reg::PLL1FRACR, 6144 << 3).unwrap();
    assert_eq!(read(&mut mcu, reg::PLL1FRACR), 6144 << 3);
    assert_khz(&mut mcu, 40_500);
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN | FRACEN).unwrap();
    assert_khz(&mut mcu, 40_750);
    let set =
        "a change of PLL1's fraction while its PLLxFRACEN is set (RM0456 rev 7 section 11.4.6)";
    assert_eq!(write(&mut mcu, reg::PLL1FRACR, 0), refusal(set));
}

/// RM0456 rev 7 section 11.4.6: a PLL runs in integer mode "when PLLxFRACEN is
/// 0, and the PLL is enabled with PLLxON".
#[test]
fn pll1_starts_in_integer_mode_without_pll1fracen() {
    let mut mcu = at_range_3(Param::Typical);
    write(&mut mcu, reg::PLL1FRACR, 4096 << 3).unwrap();
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN | FRACEN).unwrap();
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN).unwrap();
    write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
    pass(&mut mcu, Time::from_us(30));
    write(&mut mcu, reg::CFGR1, PLL1).unwrap();
    assert_khz(&mut mcu, 40_000);
}

/// DS14216 rev 5 table 87: tLOCK in fractional mode is 40 us, and at most 65.
/// RM0456 rev 7 section 11.4.6: "As long as PLLxRDY = 0, PLLxFRACEN must not be
/// altered."
#[test]
fn a_pll_locks_later_in_fractional_mode() {
    for (param, lock) in [(Param::Typical, 40), (Param::Maximum, 65)] {
        let mut mcu = at_range_3(param);
        write(&mut mcu, reg::PLL1FRACR, 1 << 3).unwrap();
        write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN | FRACEN).unwrap();
        write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
        pass(&mut mcu, Time::from_us(lock - 1));
        assert_eq!(read(&mut mcu, reg::CR), CR | PLL1ON);
        let what = "a change of PLLxFRACEN before PLL1 is ready (RM0456 rev 7 section 11.4.6)";
        assert_eq!(write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN), refusal(what));
        pass(&mut mcu, Time::from_us(2));
        assert_eq!(read(&mut mcu, reg::CR), CR | PLL1ON | PLL1RDY);
        write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN).unwrap();
    }
}

/// RM0456 rev 7 section 11.4.6: "The fractional information used by the PLL is
/// reset when disabling the PLL."
#[test]
fn a_pll_needs_its_fraction_latched_again_after_it_was_off() {
    let mut mcu = at_range_3(Param::Typical);
    write(&mut mcu, reg::PLL1FRACR, 4096 << 3).unwrap();
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN | FRACEN).unwrap();
    write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
    pass(&mut mcu, Time::from_us(60));
    write(&mut mcu, reg::CR, CR).unwrap();
    let what = "PLL1 on again with a fraction that PLLxFRACEN, still set, did not latch since \
                (RM0456 rev 7 section 11.4.6)";
    assert_eq!(write(&mut mcu, reg::CR, CR | PLL1ON), refusal(what));
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN).unwrap();
    write(&mut mcu, reg::PLL1CFGR, FROM_MSIS | REN | FRACEN).unwrap();
    write(&mut mcu, reg::CR, CR | PLL1ON).unwrap();
    pass(&mut mcu, Time::from_us(60));
    write(&mut mcu, reg::CFGR1, PLL1).unwrap();
    assert_khz(&mut mcu, 40_500);
}

/// RM0456 rev 7 sections 11.8.1, 11.8.10, 11.8.11 and 11.8.19: PLL2 and PLL3
/// have registers, a ready flag and an interrupt flag of their own.
#[test]
fn pll2_and_pll3_lock_on_their_own() {
    for (index, on, ready, flag) in [(1, PLL2ON, PLL2RDY, PLL2RDYF), (2, PLL3ON, PLL3RDY, PLL3RDYF)]
    {
        let pll = &PLLS[index];
        let mut mcu = at_range_3(Param::Typical);
        write(&mut mcu, pll.cfgr, FROM_MSIS | PEN | QEN | REN).unwrap();
        // 4 MHz x 40, by 4, 5 and 3.
        let divr = 2 << 24 | 4 << 16 | 3 << 9 | 39;
        write(&mut mcu, pll.divr, divr).unwrap();
        write(&mut mcu, pll.fracr, 5 << 3).unwrap();
        assert_eq!([pll.divr, pll.fracr].map(|offset| read(&mut mcu, offset)), [divr, 5 << 3]);
        write(&mut mcu, reg::CIER, PLL2RDYF | PLL3RDYF).unwrap();
        write(&mut mcu, reg::CR, CR | on).unwrap();
        pass(&mut mcu, Time::from_us(24));
        assert_eq!((read(&mut mcu, reg::CR), read(&mut mcu, reg::CIFR)), (CR | on, 0));
        pass(&mut mcu, Time::from_us(2));
        assert_eq!((read(&mut mcu, reg::CR), read(&mut mcu, reg::CIFR)), (CR | on | ready, flag));
        assert_khz(&mut mcu, 4_000);
        write(&mut mcu, reg::CR, CR).unwrap();
        assert_eq!(read(&mut mcu, reg::CR), CR);
        mcu.reset(Reset::Software).unwrap();
        assert_eq!([pll.cfgr, pll.fracr].map(|offset| read(&mut mcu, offset)), [0, 0]);
    }
}

/// RM0456 rev 7 section 11.4.6 and DS14216 rev 5 table 87: what holds for PLL1
/// holds for the others.
#[test]
fn pll2_and_pll3_have_the_limits_of_pll1() {
    let mut mcu = powered(chip());
    let source = "PLL2 without a source (RCC_PLLxCFGR PLLxSRC)";
    assert_eq!(write(&mut mcu, reg::CR, CR | PLL2ON), refusal(source));
    write(&mut mcu, reg::PLL2CFGR, FROM_MSIS).unwrap();
    let range_4 = "PLL2 in voltage range 4 (RM0456 rev 7 table 115)";
    assert_eq!(write(&mut mcu, reg::CR, CR | PLL2ON), refusal(range_4));

    let mut mcu = at_range_3(Param::Typical);
    write(&mut mcu, reg::PLL3CFGR, FROM_HSI16).unwrap();
    write(&mut mcu, reg::CR, CR | HSION).unwrap();
    let ready = "PLL3 on a source that is not ready (RM0456 rev 7 section 11.4.6)";
    assert_eq!(write(&mut mcu, reg::CR, CR | HSION | PLL3ON), refusal(ready));
    write(&mut mcu, reg::PLL3CFGR, FROM_MSIS | QEN).unwrap();
    write(&mut mcu, reg::PLL3DIVR, divr(40, 2)).unwrap();
    let output = "an output of PLL3 too fast for the voltage range (DS14216 rev 5 table 87)";
    assert_eq!(write(&mut mcu, reg::CR, CR | HSION | PLL3ON), refusal(output));
    write(&mut mcu, reg::PLL3CFGR, FROM_MSIS).unwrap();
    write(&mut mcu, reg::CR, CR | HSION | PLL3ON).unwrap();
    for (offset, value, what) in [
        (
            reg::ICSCR1,
            0x5400_0000 | MSIRGSEL,
            "a change of the range of MSIS while a PLL or the booster runs from it",
        ),
        (
            reg::PLL3DIVR,
            divr(41, 2),
            "a change of PLL3's settings while it is on (RM0456 rev 7 section 11.4.6)",
        ),
    ] {
        assert_eq!(write(&mut mcu, offset, value), refusal(what));
    }
    // PLL2 is off.
    write(&mut mcu, reg::PLL2DIVR, divr(41, 2)).unwrap();
}

/// RM0456 rev 7 sections 11.8.13, 11.8.15 and 11.8.17: "word and half-word
/// access".
#[test]
fn the_fractions_take_no_bytes() {
    let mut mcu = chip();
    let what = "a byte access to RCC_PLLxFRACR, which takes words and half-words";
    for pll in &PLLS {
        let addr = 0x4602_0C00 + pll.fracr;
        assert_eq!(mcu.write(addr, Size::Byte, 8), refusal(what));
        assert_eq!(mcu.read(addr + 1, Size::Byte), refusal(what));
        mcu.write(addr, Size::Half, 8).unwrap();
        assert_eq!(mcu.read(addr, Size::Half), Ok(8));
    }
}
