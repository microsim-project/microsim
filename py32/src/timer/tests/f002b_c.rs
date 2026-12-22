//! Tests of the PY32F002B-C's timers against the PY32F002B-C Reference Manual
//! V1.0 ("RM"). TIM14's CH1 is on PA5 (AF5): PY32F002B-C Datasheet V1.1 table
//! 3-4.

use microsim_stm32::timer::{OC1FE, icif, icir};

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
    let net = b.mcu.pin("PA5").unwrap();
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
