//! Tests of the PY32F002B's timers against the PY32F002B Reference Manual V1.0
//! ("RM"). TIM1's CH1 to CH4 are on PA0, PA1, PA4 and PA7 (AF2), and TIM14's
//! CH1 is on PA5 (AF5): PY32F002B Datasheet V1.8 table 3-4.

use microsim_core::FindingKind;
use microsim_stm32::timer::{CC1G, OC1FE, TI1S, ccof, icif, icir};

use super::*;
use crate::py32f002b;
use crate::testing::Bench as Chip;

const GPIOA: u32 = 0x5000_0000;
const GPIOB: u32 = 0x5000_0400;
const RCC_APBENR2: u32 = 0x4002_1040;
const SYSCFG_CFGR2: u32 = 0x4001_0018;
const ADC: u32 = 0x4001_2400;
const COMP1: u32 = 0x4001_0200;
/// The pins of TIM1's channels, all of port A.
const CHANNELS: [u32; 4] = [0, 1, 4, 7];

/// The chip with the ports, SYSCFG, the ADC, the comparators and the timers
/// clocked, for a test of the timer at `base`.
fn chip(base: u32) -> Chip {
    let mut b = Chip::with(Config::new(py32f002b::device()), base);
    b.mcu.volts_set(3.3);
    b.or(0x4002_1034, 0b11).or(RCC_APBENR2, 1 | 1 << 11 | 1 << 15 | 0b111 << 20);
    b
}

/// Put pin PAx, `pin`, on alternate function `af`.
fn alternate(b: &mut Chip, pin: u32, af: u32) {
    b.or(GPIOA + 0x20, af << (4 * pin));
    let moder = b.mcu.read(GPIOA, Size::Word).unwrap();
    let moder = moder & !(0b11 << (2 * pin)) | 0b10 << (2 * pin);
    b.mcu.write(GPIOA, Size::Word, moder).unwrap();
}

/// A driver outside the chip on PAx, `pin`, which holds it low.
fn drive(b: &mut Chip, pin: u32) -> DriverId {
    let net = b.mcu.pad(&format!("PA{pin}")).unwrap();
    let outside = b.mcu.sim.component_add("outside", None);
    b.mcu.sim.rails_set(outside, b.mcu.rails);
    let driver = b.mcu.nets_mut().driver_add(net, outside, Electrical::PLACEHOLDER);
    b.mcu.drive(driver, Drive::Low);
    driver
}

/// RM section 15.4.5: ICxIR is set if "the capture event is triggered by the
/// rising edge", and ICxIF if by the falling one. Either is "cleared by
/// software or by reading TIMx_CCRx".
#[test]
fn tim1s_status_shows_which_edge_each_channel_captured() {
    for (index, pin) in CHANNELS.into_iter().enumerate() {
        let n = index + 1;
        let mut b = chip(TIM1_BASE);
        alternate(&mut b, pin, 2);
        let driver = drive(&mut b, pin);
        // CCxP alone selects falling edges, and with CCxNP, which channel 4
        // does not have, both.
        let both = if n < 4 { (0b1011) << (4 * index) } else { 0b0011 << (4 * index) };
        let ccmr = if n < 3 { reg::CCMR1 } else { reg::CCMR2 };
        b.at(50).set(ccmr, 0b01 << (8 * (index % 2))).set(reg::CCER, both);
        b.at(100).set(reg::CR1, CEN);
        let flags = ccif(n) | ccof(n) | icir(n) | icif(n);
        b.mcu.drive(driver, Drive::High);
        let rose = if n < 4 { ccif(n) | icir(n) } else { 0 };
        assert_eq!(b.at(110).read(reg::SR) & flags, rose, "channel {n}");
        b.mcu.drive(driver, Drive::Low);
        let fell = if n < 4 { rose | ccof(n) | icif(n) } else { ccif(n) | icif(n) };
        assert_eq!(b.at(120).read(reg::SR) & flags, fell, "channel {n}");
        // Software clears each with a 0. The manual does not say what a
        // halfword write does to the upper half, so that is refused.
        let half = b.mcu.write(TIM1_BASE + reg::SR, Size::Half, 0).unwrap_err().to_string();
        assert!(
            half.contains("a halfword write to a timer register with bits in the other half"),
            "{half}"
        );
        b.set(reg::SR, 0xFF_0000);
        assert_eq!(b.read(reg::SR), fell & 0xFF_0000, "channel {n}");
        assert_eq!(b.set(reg::SR, !icir(n)).read(reg::SR), icif(n), "channel {n}");
        b.read(reg::ccr(n));
        assert_eq!(b.read(reg::SR), 0, "channel {n}");
    }
}

/// RM section 16.4.3: TIM14_SR has IC1IR and IC1IF for its one channel, as
/// TIM1_SR has them.
#[test]
fn tim14s_status_shows_which_edge_it_captured() {
    let mut b = chip(TIM14_BASE);
    alternate(&mut b, 5, 5);
    let driver = drive(&mut b, 5);
    b.at(50).set(reg::CCMR1, 0b01).set(reg::CCER, CC1E | CC1P | CC1NP);
    b.at(100).set(reg::CR1, CEN);
    let flags = ccif(1) | ccof(1) | icir(1) | icif(1);
    b.mcu.drive(driver, Drive::High);
    assert_eq!(b.at(110).read(reg::SR) & flags, ccif(1) | icir(1));
    b.read(reg::CCR1);
    assert_eq!(b.read(reg::SR) & flags, 0);
    b.mcu.drive(driver, Drive::Low);
    assert_eq!(b.at(120).read(reg::SR) & flags, ccif(1) | icif(1));
}

/// RM section 15.4.5: the flags are set "only if the corresponding channel is
/// configured for input capture" and an edge triggers the capture, so not by a
/// match or by CCxG. The PY32F030 does not have them: PY32F030 Reference Manual
/// V1.6 section 17.4.5.
#[test]
fn only_an_edge_sets_the_flags_of_edges() {
    let edges = 0xFF_0000;
    let mut b = chip(TIM1_BASE);
    b.set(reg::CCR1, 5).at(100).set(reg::CR1, CEN);
    assert_eq!(b.at(120).read(reg::SR) & (CC1IF | edges), CC1IF);
    let mut b = chip(TIM1_BASE);
    b.set(reg::CCMR1, 0b01).set(reg::EGR, CC1G);
    assert_eq!(b.read(reg::SR) & (CC1IF | edges), CC1IF);
    let mut b = bench(TIM1_BASE);
    b.alternate(8, 2).drive("PA8", Drive::Low, 10).at(50);
    b.set(reg::CCMR1, 0b01).set(reg::CCER, CC1E).at(100).set(reg::CR1, CEN);
    b.drive("PA8", Drive::High, 110).at(120);
    assert_eq!(b.read(reg::SR) & (CC1IF | edges), CC1IF);
}

/// RM section 15.4.5 does not say which flag a capture from TRC sets.
#[test]
fn capturing_from_trc_is_refused() {
    let mut b = chip(TIM1_BASE);
    b.set(reg::CR2, TI1S);
    assert!(b.refused(reg::CCMR1, 0b11).contains("capturing from TRC"));
}

/// RM section 15.4.3, "TIM1 Internal trigger connection": ITR0 is TIM14, and
/// the others are reserved. The model has TIM14's OC1 there.
#[test]
fn tim14_starts_tim1() {
    let mut b = chip(TIM1_BASE);
    let mut tim14 = |offset, value| b.mcu.write(TIM14_BASE + offset, Size::Word, value).unwrap();
    tim14(reg::CCR1, 10);
    tim14(reg::CCMR1, oc1m(mode::PWM2));
    tim14(reg::CCER, CC1E);
    b.set(reg::SMCR, 0b110).at(100);
    b.mcu.write(TIM14_BASE + reg::CR1, Size::Word, CEN).unwrap();
    assert_eq!(b.at(109).read(reg::CR1) & CEN, 0);
    b.at(150);
    assert_eq!(b.read(reg::CR1) & CEN, CEN);
    // OC1REF rises at 110, and the counter runs from then.
    assert!((38..=40).contains(&b.read(reg::CNT)), "{}", b.read(reg::CNT));
    for trigger in 1..4 {
        let text = chip(TIM1_BASE).refused(reg::SMCR, trigger << 4 | 0b110);
        assert!(text.contains("internal trigger that the timer does not have"), "{text}");
    }
}

/// RM section 16.4.1, OPM: "Counter stops counting at the next update event
/// (clearing the bit CEN)". The pin is high from CCR1 to the end of the pulse.
#[test]
fn tim14_makes_one_pulse() {
    let mut b = chip(TIM14_BASE);
    alternate(&mut b, 5, 5);
    b.set(reg::ARR, 9).set(reg::CCR1, 4).set(reg::CCMR1, oc1m(mode::PWM2)).set(reg::CCER, CC1E);
    b.at(100).set(reg::CR1, OPM | CEN);
    assert_eq!((b.at(109).read(reg::CNT), b.read(reg::CR1)), (9, OPM | CEN));
    assert_eq!((b.at(150).read(reg::CNT), b.read(reg::CR1)), (0, OPM));
    let clock = b.mcu.chip.clock();
    let history = b.mcu.nets().history(b.mcu.pad("PA5").unwrap()).iter();
    let changes = history.map(|&(time, level)| (clock.edge_at_or_after(time), level));
    let changes: Vec<_> = changes.filter(|&(cycle, _)| cycle > 100).collect();
    assert_eq!(changes, [(104, Level::High), (110, Level::Low)]);
}

/// RM section 16.4.11: TI1_RMP 01 is reserved. RM sections 15.4 and 16.4: there
/// are no DMA requests, and TIM14 has no OC1FE.
#[test]
fn what_the_timers_lack_is_refused() {
    chip(TIM14_BASE).set(reg::OR, 0);
    for (base, offset, value, why) in [
        (TIM14_BASE, reg::OR, 0b01, "reserved TI1_RMP value"),
        (TIM14_BASE, reg::CCMR1, OC1FE, "this chip lacks"),
        (TIM14_BASE, reg::DIER, UDE, "reserved bit of TIMx_DIER"),
        (TIM1_BASE, reg::CR2, CCDS, "this chip lacks"),
        (TIM1_BASE, reg::DIER, UDE, "this chip lacks"),
        (TIM1_BASE, reg::DIER, timer::TDE, "this chip lacks"),
        (TIM1_BASE, reg::DCR, 0, "0x48"),
        (TIM1_BASE, reg::DMAR, 0, "0x4c"),
    ] {
        let text = chip(base).refused(offset, value);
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

/// RM section 10.1.2: COMP1_BRK_TIM1, bit 3 of SYSCFG_CFGR2, has COMP1 break
/// TIM1. COMP1 has PB1 against PB0, and BKIN is on PB4 (AF2), active high and
/// low.
#[test]
fn a_comparator_breaks_tim1() {
    for connected in [true, false] {
        let mut b = chip(TIM1_BASE);
        let gnd = b.mcu.rails.gnd;
        let [plus, minus, bkin] = ["PB1", "PB0", "PB4"].map(|pin| b.mcu.pad(pin).unwrap());
        b.mcu.sim.source_add(bkin, gnd, 0.0);
        b.or(GPIOB + 0x20, 2 << 16);
        let moder = b.mcu.read(GPIOB, Size::Word).unwrap();
        b.mcu.write(GPIOB, Size::Word, moder & !(0b11 << 8) | 0b10 << 8).unwrap();
        let plus = b.mcu.sim.source_add(plus, gnd, 1.0);
        b.mcu.sim.source_add(minus, gnd, 2.0);
        b.mcu.write(COMP1, Size::Word, 1).unwrap();
        b.mcu.write(SYSCFG_CFGR2, Size::Word, u32::from(connected) << 3).unwrap();
        b.set(reg::BDTR, MOE | BKE | BKP).at(1000);
        assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), (MOE, 0));
        b.mcu.sim.source_set(plus, 3.0);
        b.at(1100);
        let expected = if connected { (0, BIF) } else { (MOE, 0) };
        assert_eq!((b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF), expected);
    }
}

/// RM section 15.3.12, a break: "The MOE bit is cleared asynchronously […] This
/// feature functions even if the MCU oscillator is off". OC1 on PA0 goes low
/// without TIM1's clock, once BKIN on PB4 is at its active level, low.
#[test]
fn a_break_turns_the_outputs_off_without_the_clock() {
    let mut b = chip(TIM1_BASE);
    b.mcu.sim.allow(FindingKind::ClockStopped);
    let gnd = b.mcu.rails.gnd;
    let bkin = b.mcu.pad("PB4").unwrap();
    let bkin = b.mcu.sim.source_add(bkin, gnd, 3.3);
    b.or(GPIOB + 0x20, 2 << 16);
    let moder = b.mcu.read(GPIOB, Size::Word).unwrap();
    b.mcu.write(GPIOB, Size::Word, moder & !(0b11 << 8) | 0b10 << 8).unwrap();
    alternate(&mut b, 0, 2);
    b.set(reg::CCMR1, oc1m(0b101)).set(reg::CCER, CC1E).set(reg::BDTR, MOE | OSSI | BKE);
    let clocks = b.mcu.read(RCC_APBENR2, Size::Word).unwrap();
    assert_eq!(b.clocks(RCC_APBENR2, clocks & !(1 << 11), 1000), Ok(()));
    let output = b.mcu.pad("PA0").unwrap();
    assert_eq!(b.at(1100).mcu.nets().level(output), Level::High);
    b.mcu.sim.source_set(bkin, 0.0);
    assert_eq!(b.at(1200).mcu.nets().level(output), Level::Low);
}

/// RM section 13.10.4, EXTSEL 000: TIM1's TRGO starts a conversion.
#[test]
fn tim1s_trigger_output_starts_the_adc() {
    let mut b = chip(TIM1_BASE);
    let (net, gnd) = (b.mcu.pad("PB1").unwrap(), b.mcu.rails.gnd);
    b.mcu.sim.source_add(net, gnd, 1.0);
    for (offset, value) in [
        (0x10, 0b0010 << 28), // ADC_CFGR2: PCLK / 4
        (0x28, 1),            // ADC_CHSELR: channel 0
        (0x0C, 0b01 << 10),   // ADC_CFGR1: EXTEN, a rising edge
        (0x08, 1),            // ADC_CR: ADEN
    ] {
        b.mcu.write(ADC + offset, Size::Word, value).unwrap();
    }
    b.at(200);
    b.mcu.write(ADC + 0x08, Size::Word, 0b101).unwrap(); // ADSTART
    b.set(reg::CR2, 0b010 << 4).set(reg::ARR, 499); // MMS: update
    b.at(1000).set(reg::CR1, CEN);
    let eoc = |b: &mut Chip| b.mcu.read(ADC, Size::Word).unwrap() & 1 << 2;
    assert_eq!(eoc(b.at(1490)), 0);
    assert_ne!(eoc(b.at(1700)), 0);
}

/// The manual does not say what a halfword write does to the other half of the
/// word, so it works only where that half is reserved: the upper one of all
/// registers but TIMx_SR (RM chapters 15 and 16).
#[test]
fn a_halfword_is_written_where_the_other_half_is_reserved() {
    for base in [TIM1_BASE, TIM14_BASE] {
        let mut b = chip(base);
        for (offset, value) in [(reg::CCMR1, oc1m(mode::PWM1)), (reg::PSC, 7), (reg::CCER, CC1E)] {
            b.mcu.write(base + offset, Size::Half, value).unwrap();
            assert_eq!(b.read(offset), value, "{base:#x} {offset:#x}");
            let upper = b.mcu.write(base + offset + 2, Size::Half, 0).unwrap_err().to_string();
            assert!(upper.contains("with bits in the other half"), "{upper}");
            assert_eq!(b.read(offset), value, "{base:#x} {offset:#x}");
        }
    }
}
