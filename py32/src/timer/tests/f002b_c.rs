//! Tests of the PY32F002B-C's timers against the PY32F002B-C Reference Manual
//! V1.0 ("RM"). TIM14's CH1 is on PA5 (AF5): PY32F002B-C Datasheet V1.1 table
//! 3-4. TIM1's is there too (AF2).

use microsim_stm32::timer::{OC1CE, OC1FE, icif, icir};

use super::*;
use crate::py32f002b_c;
use crate::testing::Bench as Chip;

const GPIOA: u32 = 0x5000_0000;
const RCC_APBENR2: u32 = 0x4002_1040;

/// The chip with port A, SYSCFG and the timers clocked, for a test of the timer
/// at `base`.
fn chip(base: u32) -> Chip {
    let mut b = Chip::with(Config::new(py32f002b_c::device()), base);
    b.or(0x4002_1034, 1).or(RCC_APBENR2, 1 | 1 << 11 | 1 << 15);
    b
}

/// RM sections 16.4.1, 16.4.5 and 16.4.11: bit 3 of TIM14_CR1 and bit 2 of
/// TIM14_CCMR1 are reserved, and so are TI1_RMP 01 and 10.
#[test]
fn tim14_has_no_one_pulse_mode_and_captures_no_hse() {
    for (offset, value, why) in [
        (reg::CR1, OPM, "reserved bit of TIMx_CR1"),
        (reg::CCMR1, OC1FE, "this chip lacks"),
        (reg::OR, 0b01, "reserved TI1_RMP value"),
        (reg::OR, 0b10, "reserved TI1_RMP value"),
    ] {
        let text = chip(TIM14_BASE).refused(offset, value);
        assert!(text.to_lowercase().contains(&why.to_lowercase()), "{offset:#x}: {text}");
    }
}

/// RM section 16.4.11: TI1_RMP 11 has TIM14 capture MCO. Section 8.6.3 has the
/// HSI, 24 MHz, on it with MCOSEL 011, which MCOPRE 111 divides by 128.
#[test]
fn tim14_captures_mco() {
    let mut b = chip(TIM14_BASE);
    b.or(RCC_CFGR, 0b111 << 28 | 0b011 << 24);
    captures(&mut b, 24_000_000, 0b11, 187_500.0);
}

/// RM section 16.4.3: TIM14_SR has IC1IR and IC1IF for its one channel.
#[test]
fn tim14s_status_shows_which_edge_it_captured() {
    let mut b = chip(TIM14_BASE);
    b.or(GPIOA + 0x20, 5 << 20);
    let moder = b.mcu.read(GPIOA, Size::Word).unwrap();
    b.mcu.write(GPIOA, Size::Word, moder & !(0b11 << 10) | 0b10 << 10).unwrap();
    let net = b.mcu.pad("PA5").unwrap();
    let outside = b.mcu.sim.add_component("outside", None);
    b.mcu.sim.set_rails(outside, b.mcu.rails);
    let driver = b.mcu.nets_mut().add_driver(net, outside, Electrical::PLACEHOLDER);
    b.mcu.drive(driver, Drive::Low);
    b.at(50).set(reg::CCMR1, 0b01).set(reg::CCER, CC1E | CC1P | CC1NP);
    b.at(100).set(reg::CR1, CEN);
    b.mcu.drive(driver, Drive::High);
    assert_eq!(b.at(110).read(reg::SR) & (icir(1) | icif(1)), icir(1));
    b.read(reg::CCR1);
    b.mcu.drive(driver, Drive::Low);
    assert_eq!(b.at(120).read(reg::SR) & (icir(1) | icif(1)), icif(1));
}

// ---- what SYSCFG gives TIM1 ----

const SYSCFG: u32 = 0x4001_0000;
/// PWM mode 1 with OCxCE on channel 1.
const CLEARED_PWM: u32 = oc1m(mode::PWM1) | OC1CE;

/// The chip with both comparators low, PB1 and PA3 at 1 V against PB0 and PA4
/// at 2 V, and TIM1's CH1 on PA5 (AF2).
fn chip_with_comparators() -> Chip {
    let mut b = chip(TIM1_BASE);
    b.mcu.set_volts(3.3);
    let gnd = b.mcu.rails.gnd;
    for (pin, volts) in [("PB1", 1.0), ("PB0", 2.0), ("PA3", 1.0), ("PA4", 2.0)] {
        let net = b.mcu.pad(pin).unwrap();
        b.mcu.sim.add_source(net, gnd, volts);
    }
    b.or(RCC_APBENR2, 0b11 << 21).or(0x4001_0200, 1).or(0x4001_0210, 1);
    b.or(GPIOA + 0x20, 2 << 20);
    let moder = b.mcu.read(GPIOA, Size::Word).unwrap();
    b.mcu.write(GPIOA, Size::Word, moder & !(0b11 << 10) | 0b10 << 10).unwrap();
    b.at(200);
    b
}

/// Put the positive input of COMP1 or COMP2 at `volts`.
fn compare(b: &mut Chip, comparator: usize, volts: f64) {
    let (net, gnd) = (b.mcu.pad(["PB1", "PA3"][comparator - 1]).unwrap(), b.mcu.rails.gnd);
    let source = b.mcu.nets().source_between(net, gnd).unwrap();
    b.mcu.sim.set_source(source, volts);
}

/// RM section 10.1.1, TIM1_IC1_SRC: "00, 11: TIM1 CH1 IO, 01: COMP1, 10:
/// COMP2".
#[test]
fn syscfg_selects_what_tim1s_channel_1_captures() {
    for (select, source) in [(0b00, 0), (0b01, 1), (0b10, 2), (0b11, 0)] {
        let mut b = chip_with_comparators();
        b.or(SYSCFG, select << 2);
        let net = b.mcu.pad("PA5").unwrap();
        let outside = b.mcu.sim.add_component("outside", None);
        b.mcu.sim.set_rails(outside, b.mcu.rails);
        let driver = b.mcu.nets_mut().add_driver(net, outside, Electrical::PLACEHOLDER);
        b.mcu.drive(driver, Drive::Low);
        b.at(250).set(reg::CCMR1, 0b01).set(reg::CCER, CC1E).at(300).set(reg::CR1, CEN);
        for raised in 0..3 {
            let now = b.mcu.cycles();
            match raised {
                0 => b.mcu.drive(driver, Drive::High),
                comparator => compare(&mut b, comparator, 3.0),
            }
            b.at(now + 20);
            let expected = if raised == source { CC1IF | icir(1) } else { 0 };
            assert_eq!(b.read(reg::SR) & (CC1IF | icir(1)), expected, "{select:#b}, {raised}");
            if raised == source {
                // The comparators take 200 ns, 5 cycles, to rise (DS table
                // 5-26).
                let delay = if source == 0 { 0 } else { 5 };
                assert_eq!(u64::from(b.read(reg::CCR1)), now - 300 + delay);
            }
        }
    }
}

/// RM section 10.1.1, COMPx_OCREF_CLR_TIM1: "COMP1 output as TIM1 ocref clr
/// input", and the same for COMP2. RM section 15.4.3: with OCCS clear, "OCREF
/// clear source is connected to OCREF_CLR input". RM section 15.3.13: OCxREF
/// "can be cleared when a high level is applied on the OCREF_CLR_INPUT".
#[test]
fn a_comparator_that_syscfg_connects_clears_ocxref() {
    for (connected, comparator, occs, clears) in [
        (0, 1, 0, false),
        (1 << 4, 1, 0, true),
        (1 << 4, 2, 0, false),
        (1 << 5, 1, 0, false),
        (1 << 5, 2, 0, true),
        (0b11 << 4, 1, 0, true),
        (0b11 << 4, 2, 0, true),
        // With OCCS set the input is ETR, which nothing raises here.
        (0b11 << 4, 1, OCCS, false),
    ] {
        let mut b = chip_with_comparators();
        b.or(SYSCFG, connected);
        // ETR_SRC_TIM1: a comparator that stays low.
        b.or(SYSCFG + 0x18, if comparator == 1 { 0b10 << 9 } else { 0b01 << 9 });
        b.set(reg::ARR, 99).set(reg::CCR1, 80).set(reg::CCMR1, CLEARED_PWM);
        b.set(reg::SMCR, occs).set(reg::CCER, CC1E).set(reg::BDTR, MOE | OSSI);
        b.at(300).set(reg::CR1, CEN).at(320);
        let net = b.mcu.pad("PA5").unwrap();
        let high = |b: &Chip| b.mcu.nets().level(net) == Level::High;
        assert!(high(&b));
        compare(&mut b, comparator, 3.0);
        b.at(330);
        assert_eq!(high(&b), !clears, "SYSCFG_CFGR1 {connected:#x}, COMP{comparator}");
        // It stays low until the next period, once the comparator is low.
        compare(&mut b, comparator, 1.0);
        b.at(370);
        assert_eq!(high(&b), !clears);
        b.at(410);
        assert!(high(&b));
    }
}

/// RM section 15.4.7: without OCxCE, OCxREF "is not affected".
#[test]
fn a_comparator_does_not_clear_ocxref_without_ocxce() {
    let mut b = chip_with_comparators();
    b.or(SYSCFG, 1 << 4);
    b.set(reg::ARR, 99).set(reg::CCR1, 80).set(reg::CCMR1, oc1m(mode::PWM1));
    b.set(reg::CCER, CC1E).set(reg::BDTR, MOE | OSSI).at(300).set(reg::CR1, CEN);
    compare(&mut b, 1, 3.0);
    b.at(330);
    assert_eq!(b.mcu.nets().level(b.mcu.pad("PA5").unwrap()), Level::High);
}
