//! Tests of what the PY32F07x's COMP3 does to the timers, by the PY32F07X
//! Reference Manual V0.2 ("RM"). The pins are those of the PY32F072 Datasheet
//! V1.3 tables 3-3 to 3-6.

use super::f040::{BREAKS, SYSCFG, TIM2_BASE, alternate, clocked, drive};
use super::*;
use crate::py32f072;
use crate::testing::Bench as Chip;

/// The chip with COMP3 low from cycle 200 on: PB11 at 1 V against PB14 at 2 V.
fn chip(base: u32) -> Chip {
    let mut b = clocked(Config::new(py32f072::device()).revision("C").unwrap(), base);
    let gnd = b.mcu.rails.gnd;
    for (pin, volts) in [("PB11", 1.0), ("PB14", 2.0)] {
        let net = b.mcu.pad(pin).unwrap();
        b.mcu.sim.add_source(net, gnd, volts);
    }
    b.or(0x4002_1040, 1 << 22).or(0x4001_0220, 2 << 6 | 3 << 2 | 1); // COMP3EN, COMP3_CSR
    b.at(200);
    b
}

/// Put COMP3's output at high.
fn raise(b: &mut Chip) {
    let (net, gnd) = (b.mcu.pad("PB11").unwrap(), b.mcu.rails.gnd);
    let source = b.mcu.nets().source_between(net, gnd).unwrap();
    b.mcu.sim.set_source(source, 3.0);
}

/// RM section 11.1.2, COMP3 BRK_TIMx: "COMP3 output is used as the TIM1 break
/// input", and the same for TIM15, TIM16 and TIM17.
#[test]
fn comp3_breaks_the_timer_that_syscfg_connects_it_to() {
    for (index, (base, pin, af)) in BREAKS.into_iter().enumerate() {
        for (connected, bit) in [5, 8, 11, 14].into_iter().enumerate() {
            let mut b = chip(base);
            alternate(&mut b, pin, af);
            drive(&mut b, pin);
            b.or(SYSCFG + 4, 1 << bit).set(reg::BDTR, MOE | BKE | BKP).at(300);
            assert_eq!(b.read(reg::BDTR) & MOE, MOE);
            raise(&mut b);
            b.at(320);
            let expected = if connected == index { (0, BIF) } else { (MOE, 0) };
            let found = (b.read(reg::BDTR) & MOE, b.read(reg::SR) & BIF);
            assert_eq!(found, expected, "{base:#x}, bit {bit}");
        }
    }
}

/// RM section 11.1.2, COMP3_Ocref_CLR_TIMx.
#[test]
fn comp3_clears_ocxref_of_the_timer_that_syscfg_connects_it_to() {
    let timers = [(TIM1_BASE, "PA8", 2), (TIM2_BASE, "PA0", 2), (TIM3_BASE, "PA6", 1)];
    for (index, (base, pin, af)) in timers.into_iter().enumerate() {
        for (connected, bit) in [21, 22, 23].into_iter().enumerate() {
            let mut b = chip(base);
            alternate(&mut b, pin, af);
            b.or(SYSCFG + 4, 1 << bit).set(reg::ARR, 99).set(reg::CCR1, 80);
            b.set(reg::CCMR1, oc1m(mode::PWM1) | timer::OC1CE).set(reg::CCER, CC1E);
            if base == TIM1_BASE {
                b.set(reg::BDTR, MOE);
            }
            b.at(300).set(reg::CR1, CEN).at(320);
            let net = b.mcu.pad(pin).unwrap();
            assert_eq!(b.mcu.nets().level(net), Level::High);
            raise(&mut b);
            b.at(330);
            let expected = if connected == index { Level::Low } else { Level::High };
            assert_eq!(b.mcu.nets().level(net), expected, "{base:#x}, bit {bit}");
        }
    }
}

/// RM section 11.1.1, TIM1_IC1_SRC, TIM2_IC4_SRC and TIM3_IC1_SRC: "11: from
/// comp 3".
#[test]
fn a_channel_captures_comp3() {
    for (base, shift, channel) in [(TIM1_BASE, 2, 1), (TIM2_BASE, 4, 4), (TIM3_BASE, 6, 1)] {
        let (ccmr, input, enable) = match channel {
            1 => (reg::CCMR1, 0b01, CC1E),
            _ => (reg::CCMR2, 0b01 << 8, CC1E << 12),
        };
        let mut b = chip(base);
        b.or(SYSCFG, 0b11 << shift);
        b.at(250).set(ccmr, input).set(reg::CCER, enable).at(300).set(reg::CR1, CEN);
        assert_eq!(b.at(310).read(reg::SR) & ccif(channel), 0);
        raise(&mut b);
        assert_ne!(b.at(320).read(reg::SR) & ccif(channel), 0, "{base:#x}");
    }
}

/// RM section 11.1.1, ETR_SRC_TIM1, ETR_SRC_TIM2 and ETR_SRC_TIM3: "3'b100: ETR
/// from COMP3".
#[test]
fn comp3_is_a_source_of_etr() {
    for (base, shift) in [(TIM1_BASE, 8), (TIM2_BASE, 12), (TIM3_BASE, 16)] {
        let mut b = chip(base);
        b.or(SYSCFG, 0b100 << shift);
        b.at(250).set(reg::SMCR, timer::ECE).at(300).set(reg::CR1, CEN);
        assert_eq!(b.at(310).read(reg::CNT), 0);
        raise(&mut b);
        assert_eq!(b.at(320).read(reg::CNT), 1, "{base:#x}");
    }
}
