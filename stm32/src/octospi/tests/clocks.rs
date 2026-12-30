//! Tests of the kernel clock that RCC_CCIPR2's OCTOSPISEL selects: RM0456 rev 7
//! section 11.8.47.

use super::*;
use crate::rcc::u5::kernels::tests::select;
use crate::rcc::u5::pll::{FROM_MSIS, QEN};
use crate::rcc::u5::pll_tests::to_160_mhz;
use crate::rcc::u5::tests::refusal;
use crate::rcc::u5::{MSIRGSEL, PLL2ON, reg as rcc};

const RCC: u32 = 0x4602_0C00;
const ENABLE: (u32, u32) = (0x90, OCTOSPI1EN);
const OCTOSPISEL: u32 = 0b11 << 20;

/// The time between the rising edges of CLK while an instruction goes out.
fn period(b: &mut Bench) -> Time {
    let from = b.now();
    b.instruct(0x06);
    let history = b.mcu.nets().history(b.clk).iter();
    let rises = history.filter(|&&(at, level)| at > from && level == Level::High);
    let rises: Vec<_> = rises.map(|edge| edge.0).collect();
    assert_eq!(rises.len(), 8);
    let period = rises[1] - rises[0];
    // To the picosecond, by which edges are rounded.
    let is_period = |pair: &[Time]| (pair[1] - pair[0]).as_ps().abs_diff(period.as_ps()) <= 1;
    assert!(rises.windows(2).all(is_period), "{rises:?}");
    period
}

/// The board with the chip at 160 MHz, and PLL2's output Q at `hz` on MSIS, as
/// `n` × 4 MHz / `q`.
fn with_pll2(n: u32, q: u32) -> Bench {
    let mut b = board(to_160_mhz(chip(READER)));
    // NCS high for 50 ns at 200 MHz.
    b.set(reg::DCR1, SIZED | 9 << 8).set(reg::DCR2, 1).set(reg::CR, EN);
    b.poke(RCC + rcc::PLL2CFGR, FROM_MSIS | QEN);
    b.poke(RCC + rcc::PLL2DIVR, 1 << 24 | (q - 1) << 16 | 1 << 9 | (n - 1));
    b.or(RCC + rcc::CR, PLL2ON).pass(Time::from_us(100));
    b
}

/// It runs from SYSCLK, MSIK, or the output Q of PLL1 or PLL2.
#[test]
fn octospisel_selects_the_kernel_clock() {
    let mut b = bench();
    assert_eq!(period(&mut b), Time::from_ns(500));
    // MSIK at 1 MHz, which is range 0b0111 (section 11.8.2).
    b.poke(RCC + rcc::ICSCR1, 0x4700_0000 | MSIRGSEL);
    select(&mut b.mcu, ENABLE, rcc::CCIPR2, OCTOSPISEL, 0b01);
    let msik = period(&mut b);
    assert_eq!(msik, Time::from_us(2));

    // PLL2's output Q at 4 MHz × 50 / 2, which is 100 MHz.
    let mut b = with_pll2(50, 2);
    assert_eq!(period(&mut b), Time::from_ps(12_500));
    select(&mut b.mcu, ENABLE, rcc::CCIPR2, OCTOSPISEL, 0b11);
    assert_eq!(period(&mut b), Time::from_ns(20));
    // PLL1's at 320 MHz / 4.
    b.or(RCC + rcc::PLL1CFGR, QEN);
    select(&mut b.mcu, ENABLE, rcc::CCIPR2, OCTOSPISEL, 0b10);
    let divider = b.peek(RCC + rcc::PLL1DIVR) >> 16 & 0x7F;
    assert_eq!(period(&mut b), Time::from_ps(6_250 * (u64::from(divider) + 1)));
}

/// DS14216 rev 5 table 87: the output Q runs at up to 200 MHz for the OCTOSPI.
/// Table 128: CLK runs at up to 100 MHz.
#[test]
fn the_kernel_clock_runs_at_up_to_200_mhz() {
    let mut b = with_pll2(100, 2);
    select(&mut b.mcu, ENABLE, rcc::CCIPR2, OCTOSPISEL, 0b11);
    assert_eq!(period(&mut b), Time::from_ns(10));
    b.clean();
    // With VDD below 2.7 V, it is 93 MHz.
    b.mcu.volts_set(2.65);
    b.set(reg::IR, 0x06);
    let (kind, by) = finding(b.stops(Time::from_us(1)));
    assert_eq!((kind, by.as_str()), (FindingKind::ClockFrequency, BY));
}

/// The PLL has to run while it clocks the peripheral.
#[test]
fn the_output_q_stays_while_it_clocks_the_octospi() {
    let mut b = with_pll2(50, 2);
    let cr = b.peek(RCC + rcc::CR);
    b.poke(AHB2ENR2, 0).poke(RCC + rcc::CCIPR2, OCTOSPISEL);
    b.poke(RCC + rcc::CR, cr & !PLL2ON);
    let not_ready = "the clock of a peripheral whose kernel clock (RCC_CCIPR) is off or not ready";
    let enable = |b: &mut Bench| b.mcu.write(AHB2ENR2, Size::Word, OCTOSPI1EN);
    assert_eq!(enable(&mut b), refusal(not_ready));
    b.pass(Time::from_us(10)).poke(RCC + rcc::CR, cr | PLL2ON);
    assert_eq!(enable(&mut b), refusal(not_ready), "not locked yet");
    b.pass(Time::from_us(100));
    enable(&mut b).unwrap();
    let used = "the output Q of a PLL stopping or changing its frequency while a peripheral with \
                it as kernel clock is clocked in RCC";
    assert_eq!(b.mcu.write(RCC + rcc::CR, Size::Word, cr & !PLL2ON), refusal(used));
    b.poke(AHB2ENR2, 0).poke(RCC + rcc::CR, cr & !PLL2ON);
}
