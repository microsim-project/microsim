//! Tests of TIM1's and TIM17's clocks against the PY32F032 Reference Manual
//! (Chinese) V0.3 section 8.7.17, on a whole PY32F032.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;

use crate::py32f032::{Config, device};
use crate::testing::Bench;

const RCC: u32 = 0x4002_1000;
const CR: u32 = 0x00;
const CFGR: u32 = 0x08;
const PLLCFGR: u32 = 0x0C;
const APBENR2: u32 = 0x40;
const CCIPR: u32 = 0x54;
const FLASH_ACR: u32 = 0x4002_2000;
const PLLRDY: u32 = 1 << 25;
/// HSION, PLLON and PLLDIV.
const ON: u32 = 1 << 26 | 1 << 24 | 1 << 8;
const PLL: u32 = 0b010;
const TIM1SEL: u32 = 1 << 22;
const TIM17SEL: u32 = 1 << 23;
const TIM1EN: u32 = 1 << 11;
const TIM17EN: u32 = 1 << 18;
/// Each timer's selection, clock enable and address.
const TIMERS: [(u32, u32, u32); 2] =
    [(TIM1SEL, TIM1EN, 0x4001_2C00), (TIM17SEL, TIM17EN, 0x4001_4800)];

fn later(b: &mut Bench, time: Time) {
    let end = b.mcu.now() + time;
    b.mcu.advance_to(end).unwrap();
}

/// The chip on the HSI, with the PLL at 144 MHz and RCC_CR at `cr`.
fn locked(cr: u32) -> Bench {
    let mut b = Bench::with(Config::new(device()), RCC);
    b.mcu.write(FLASH_ACR, Size::Word, 2).unwrap();
    b.set(PLLCFGR, 16 << 2).set(CR, cr);
    later(&mut b, Time::from_us(60));
    assert_ne!(b.read(CR) & PLLRDY, 0);
    b
}

/// The same at 72 MHz from the PLL.
fn bench() -> Bench {
    let mut b = locked(ON);
    b.set(CFGR, PLL);
    assert_eq!(b.mcu.chip.clock().hz(), 72_000_000);
    b
}

/// How far the counter of the timer at `base` goes in 100 us.
fn counts(b: &mut Bench, base: u32) -> u32 {
    b.mcu.write(base, Size::Word, 1).unwrap(); // TIMx_CR1: CEN
    later(b, Time::from_us(1));
    let start = b.mcu.read(base + 0x24, Size::Word).unwrap();
    later(b, Time::from_us(100));
    b.mcu.read(base + 0x24, Size::Word).unwrap() - start
}

/// TIM1SEL and TIM17SEL: "0: TIMx_PCLK, 1: PLL". Chapters 17 and 20: TIM1 and
/// TIM17 count at up to 144 MHz.
#[test]
fn tim1_and_tim17_count_the_pll_at_144_mhz() {
    for (select, enable, base) in TIMERS {
        for (ccipr, counted) in [(select, 14_400), (TIM1SEL + TIM17SEL - select, 7_200)] {
            let mut b = bench();
            b.set(CCIPR, ccipr).set(APBENR2, enable);
            assert_eq!(b.read(CCIPR), ccipr);
            assert_eq!(counts(&mut b, base), counted, "{base:#x}");
        }
    }
}

/// "When the bit is 1, make sure that RCC_CR.PLLDIV is 1, or reading and
/// writing the timer's registers goes wrong."
#[test]
fn a_timer_on_the_pll_needs_plldiv() {
    let mut b = Bench::with(Config::new(device()), RCC);
    b.mcu.write(FLASH_ACR, Size::Word, 2).unwrap();
    b.set(PLLCFGR, 7 << 2).set(CR, ON & !(1 << 26));
    later(&mut b, Time::from_us(60));
    b.set(CFGR, PLL).set(CCIPR, TIM1SEL | TIM17SEL);
    for (_, enable, _) in TIMERS {
        assert!(b.refused(APBENR2, enable).contains("PLLDIV"));
    }
}

/// The manual does not say how a timer on the PLL works with another system
/// clock.
#[test]
fn a_timer_on_the_pll_needs_it_as_the_system_clock() {
    let mut b = locked(ON);
    b.set(CCIPR, TIM1SEL);
    assert!(b.refused(APBENR2, TIM1EN).contains("does not clock SYSCLK"));
    let mut b = bench();
    b.set(CCIPR, TIM1SEL).set(APBENR2, TIM1EN);
    assert!(b.refused(CFGR, 0).contains("does not clock SYSCLK"));
    b.set(APBENR2, 0).set(CFGR, 0);
    assert_eq!(b.mcu.chip.clock().hz(), 8_000_000);
}

/// The model takes the note at the other clocks for these too: "before the
/// clock source is switched, the clock enable has to be cleared."
#[test]
fn the_timers_clocks_change_only_with_their_enables_clear() {
    for (select, enable, _) in TIMERS {
        let mut b = bench();
        b.set(APBENR2, enable);
        assert!(b.refused(CCIPR, select).contains("TIM1SEL or TIM17SEL"));
        b.set(CCIPR, TIM1SEL + TIM17SEL - select).set(APBENR2, 0).set(CCIPR, select);
    }
}

/// A system reset closes the gates and clears the selections.
#[test]
fn a_system_reset_puts_the_timers_back_on_pclk() {
    let mut b = bench();
    b.set(CCIPR, TIM1SEL | TIM17SEL).set(APBENR2, TIM1EN | TIM17EN);
    b.system_reset();
    assert_eq!(b.read(CCIPR), 0);
    b.set(APBENR2, TIM1EN);
    assert_eq!(counts(&mut b, TIMERS[0].2), 800);
}
