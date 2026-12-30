//! Tests of the PY32F040-E's timers against its Reference Manual V0.2 ("RM"),
//! for what differs from the PY32F040's.

use microsim_stm32::timer::ECE;

use super::f040::{TIM2_BASE, alternate, clocked, drive};
use super::*;
use crate::py32f040_e;
use crate::testing::Bench as Chip;

const TIM15_BASE: u32 = 0x4001_4000;
const RCC_CFGR: u32 = 0x4002_1008;
const RCC_APBENR1: u32 = 0x4002_103C;
const TIMDIV_EN: u32 = 1 << 10;

fn chip(base: u32) -> Chip {
    clocked(Config::new(py32f040_e::device()), base)
}

/// RM section 21.4.12: TIMx_ARR is 0xFFFF_FFFF after reset. Section 21.2 has 32
/// bits for TIM2 alone, so TIM3 has the lower half.
#[test]
fn tim2_reloads_from_32_bits() {
    assert_eq!(chip(TIM2_BASE).read(reg::ARR), 0xFFFF_FFFF);
    assert_eq!(chip(TIM3_BASE).read(reg::ARR), 0xFFFF);
    let mut b = chip(TIM2_BASE);
    b.set(reg::CNT, 0xFFFF).at(100).set(reg::CR1, CEN);
    assert_eq!((b.at(110).read(reg::CNT), b.read(reg::SR) & UIF), (0x1_0009, 0));
}

/// RM section 24.7.3: ITR0 of TIM15 is TIM2 and ITR1 TIM3. The masters send
/// CNT_EN with MMS 001.
#[test]
fn tim2_and_tim3_start_tim15() {
    for (trigger, master) in (0..).zip([TIM2_BASE, TIM3_BASE]) {
        let mut b = chip(TIM15_BASE);
        b.mcu.write(master + reg::CR2, Size::Word, 0b001 << 4).unwrap();
        b.set(reg::SMCR, trigger << 4 | 0b110).at(100);
        b.mcu.write(master + reg::CR1, Size::Word, CEN).unwrap();
        assert_eq!(b.at(150).read(reg::CNT), 50, "ITR{trigger}");
    }
}

/// RM section 24.7.3: ITR2 of TIM15 is OC1 of TIM16, and ITR3 that of TIM17.
#[test]
fn the_outputs_of_tim16_and_tim17_start_tim15() {
    for (trigger, master) in [(2, TIM16_BASE), (3, TIM17_BASE)] {
        let mut b = chip(TIM15_BASE);
        let mut write = |offset, value| b.mcu.write(master + offset, Size::Word, value).unwrap();
        write(reg::CCR1, 10);
        write(reg::CCMR1, oc1m(mode::PWM2));
        write(reg::BDTR, MOE);
        write(reg::CCER, CC1E);
        b.set(reg::SMCR, trigger << 4 | 0b110).at(100);
        b.mcu.write(master + reg::CR1, Size::Word, CEN).unwrap();
        let count = b.at(150).read(reg::CNT);
        assert!((38..=40).contains(&count), "ITR{trigger}: {count}");
    }
}

/// RM section 21.4.3 has ECE without a restriction, and PY32F040-E Datasheet
/// V1.2 table 3-7 TIM3_ETR on PF7.
#[test]
fn tim3_counts_its_etr() {
    let mut b = chip(TIM3_BASE);
    alternate(&mut b, "PF7", 0);
    let driver = drive(&mut b, "PF7");
    b.at(50).set(reg::SMCR, ECE).at(100).set(reg::CR1, CEN);
    for cycle in [110, 120, 130] {
        b.at(cycle).mcu.drive(driver, Drive::High);
        b.at(cycle + 5).mcu.drive(driver, Drive::Low);
    }
    assert_eq!(b.at(200).read(reg::CNT), 3);
}

/// RM section 8.5.15, TIMDIV_EN: with PCLK at half of HCLK, the timers count
/// HCLK without it and PCLK with it.
#[test]
fn a_timer_counts_pclk_with_timdiv_en() {
    for (divided, count) in [(0, 100), (TIMDIV_EN, 50)] {
        let mut b = chip(TIM2_BASE);
        b.or(RCC_CFGR, 0b100 << 12).or(RCC_APBENR1, divided).at(100).set(reg::CR1, CEN);
        let counted = b.at(200).read(reg::CNT);
        assert!(counted.abs_diff(count) <= 1, "{counted}, not {count}");
    }
}
