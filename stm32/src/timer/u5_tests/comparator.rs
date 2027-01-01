//! COMP1 as an input of the timers: RM0456 rev 7 sections 54.3.2, 55.4.2 and
//! 56.4.2. The comparator is off, and POLARITY sets its output.

use super::*;
use crate::comp::tests::output_set;

/// TIMx_TISEL, TIMx_AF1 and TIMx_AF2.
const TISEL: u32 = 0x5C;
const AF1: u32 = 0x60;
const AF2: u32 = 0x64;

const BREAK_BY_COMP1: u32 = 1 << 1;
const INVERTED: u32 = 1 << 10;

/// Two edges of COMP1's output.
fn pulse(mcu: &mut Standalone) {
    for high in [true, false] {
        output_set(mcu, high);
        pass(mcu, Time::from_us(5));
    }
}

/// Tables 534, 559, 560, 562 and 578: COMP1 at TI1, TI2 and TI4.
#[test]
fn tisel_puts_comp1_on_the_inputs_of_the_u545() {
    for (timer, channel, select) in [
        (TIM1, 1, 1),
        (TIM8, 1, 1),
        (TIM2, 1, 1),
        (TIM2, 2, 1),
        (TIM2, 4, 1),
        (TIM3, 1, 1),
        (TIM3, 2, 1),
        (TIM4, 1, 1),
        (TIM4, 2, 1),
        (TIM5, 1, 4),
        (TIM5, 2, 1),
        (TIM15, 1, 2),
    ] {
        let mut mcu = chip();
        timer.enable(&mut mcu);
        let index = channel - 1;
        timer.set(
            &mut mcu,
            &[
                (TISEL, select << (8 * index)),
                (reg::CCMR1 + 4 * (index / 2), 0b01 << (8 * (index % 2))),
                (reg::CCER, CC1E << (4 * index)),
                (reg::CR1, CEN),
            ],
        );
        pass(&mut mcu, Time::from_us(5));
        let flag = CC1IF << index;
        assert_eq!(timer.read(&mut mcu, reg::SR) & flag, 0);
        pulse(&mut mcu);
        let name = timer.name;
        assert_eq!(timer.read(&mut mcu, reg::SR) & flag, flag, "{name} {channel}");
    }
}

/// Table 536: COMP1 is no input of TI3, and table 561.
#[test]
fn comp1_is_not_on_ti3() {
    for timer in [TIM1, TIM2, TIM3] {
        let mut mcu = chip();
        timer.enable(&mut mcu);
        timer.refuses(&mut mcu, TISEL, 1 << 16, "a reserved TIMx_TISEL value");
    }
}

/// Figure 552: the multiplexer of TI1 is before the XOR of TI1S.
#[test]
fn ti1s_takes_the_selected_inputs() {
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    for pad in ["PA0", "PA1", "PB10"] {
        let net = alternate(&mut mcu, pad, 1);
        let bench = mcu.sim.component_add("bench", None);
        mcu.sim.rails_set(bench, mcu.rails);
        let driver = mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER);
        mcu.drive(driver, Drive::Low);
    }
    let ti1s = 1 << 7;
    TIM2.set(&mut mcu, &[(TISEL, 1 << 8), (reg::CR2, ti1s), (reg::CCMR1, 0b01)]);
    TIM2.set(&mut mcu, &[(reg::CCER, CC1E), (reg::CR1, CEN)]);
    pass(&mut mcu, Time::from_us(5));
    assert_eq!(TIM2.read(&mut mcu, reg::SR) & CC1IF, 0);
    pulse(&mut mcu);
    assert_eq!(TIM2.read(&mut mcu, reg::SR) & CC1IF, CC1IF);
}

/// A new source of TIx while a channel captures from it, or the slave mode
/// controller follows it, is refused.
#[test]
fn a_source_in_use_does_not_change() {
    let captures = "a change of a timer's TI2 to TI4 source (TIMx_TISEL) while a channel captures \
                    from it";
    let slave = "a change of a timer's TIx source (TIMx_TISEL or TIMx_OR) while the slave mode \
                 controller uses it";
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    TIM2.set(&mut mcu, &[(TISEL, 1 << 8), (reg::CCMR1, 0b01 << 8), (reg::CCER, CC1E << 4)]);
    TIM2.refuses(&mut mcu, TISEL, 0, captures);
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    // TI2FP2 in reset mode.
    TIM2.set(&mut mcu, &[(TISEL, 1 << 8), (reg::SMCR, 0b110 << 4), (reg::SMCR, 0b110 << 4 | 4)]);
    TIM2.refuses(&mut mcu, TISEL, 0, slave);
}

/// The slave mode controller follows the selected TI1 and TI2: external clock
/// mode 1 counts the edges of COMP1.
#[test]
fn comp1_clocks_a_timer_through_ti1_and_ti2() {
    for (select, ts) in [(1, 0b101 << 4), (1 << 8, 0b110 << 4)] {
        let mut mcu = chip();
        TIM2.enable(&mut mcu);
        TIM2.set(&mut mcu, &[(TISEL, select), (reg::SMCR, ts), (reg::SMCR, ts | 0b111)]);
        TIM2.set(&mut mcu, &[(reg::CR1, CEN)]);
        for _ in 0..3 {
            pulse(&mut mcu);
        }
        assert_eq!(TIM2.read(&mut mcu, reg::CNT), 3, "{select:#x}");
    }
}

/// Tables 539 and 565: ETRSEL 0001 is COMP1, whose edges clock the timer in
/// external clock mode 2.
#[test]
fn comp1_clocks_a_timer_through_etr() {
    for timer in [TIM1, TIM8, TIM2, TIM3, TIM4, TIM5] {
        let mut mcu = chip();
        timer.enable(&mut mcu);
        timer.set(&mut mcu, &[(AF1, 1 << 14), (reg::SMCR, ECE), (reg::CR1, CEN)]);
        for _ in 0..3 {
            pulse(&mut mcu);
        }
        assert_eq!(timer.read(&mut mcu, reg::CNT), 3, "{}", timer.name);
    }
}

/// Tables 544, 566 and 583: COMP1 is tim_ocref_clr0. Section 54.3.10: a high
/// level clears OCxREF until the next update event.
#[test]
fn comp1_clears_ocref() {
    for (timer, pad, af) in
        [(TIM2, "PA0", 1), (TIM1, "PA8", 1), (TIM15, "PA2", 14), (TIM16, "PA6", 14)]
    {
        let mut mcu = chip();
        timer.enable(&mut mcu);
        let net = alternate(&mut mcu, pad, af);
        pwm(timer, &mut mcu, 1, 1000, CC1E);
        let ccmr1 = timer.read(&mut mcu, reg::CCMR1);
        timer.set(&mut mcu, &[(reg::CCMR1, ccmr1 | OC1CE), (reg::EGR, UG)]);
        if timer.name != "TIM2" {
            timer.set(&mut mcu, &[(reg::BDTR, MOE)]);
        }
        timer.set(&mut mcu, &[(reg::CR1, CEN)]);
        pass(&mut mcu, Time::from_us(5));
        assert_eq!(mcu.nets().level(net), Level::High, "{}", timer.name);
        pulse(&mut mcu);
        assert_eq!(mcu.nets().level(net), Level::Low, "{}", timer.name);
    }
}

/// Tables 541 and 581, and section 54.6.27: with BKCMP1E a high level of COMP1
/// is a break, and with BKCMP1P a low one.
#[test]
fn comp1_breaks_the_outputs() {
    for timer in [TIM1, TIM8, TIM15, TIM16, TIM17] {
        for (polarity, active) in [(0, true), (INVERTED, false)] {
            let mut mcu = chip();
            timer.enable(&mut mcu);
            output_set(&mut mcu, !active);
            timer.set(&mut mcu, &[(AF1, BREAK_BY_COMP1 | polarity)]);
            timer.set(&mut mcu, &[(reg::BDTR, BKE | BKP | MOE)]);
            pass(&mut mcu, Time::from_us(5));
            assert_eq!(timer.read(&mut mcu, reg::BDTR) & MOE, MOE, "{}", timer.name);
            assert_eq!(timer.read(&mut mcu, reg::SR) & BIF, 0);
            output_set(&mut mcu, active);
            pass(&mut mcu, Time::from_us(5));
            assert_eq!(timer.read(&mut mcu, reg::BDTR) & MOE, 0, "{}", timer.name);
            assert_eq!(timer.read(&mut mcu, reg::SR) & BIF, BIF);
        }
    }
}

/// Table 542 and section 54.6.28: BK2CMP1E has COMP1 as a source of break 2.
#[test]
fn comp1_requests_break_2() {
    let mut mcu = chip();
    TIM1.enable(&mut mcu);
    TIM1.set(&mut mcu, &[(AF1, 0), (AF2, BREAK_BY_COMP1)]);
    TIM1.set(&mut mcu, &[(reg::BDTR, BK2E | BK2P | MOE | OSSI | OSSR)]);
    pulse(&mut mcu);
    assert_eq!(TIM1.read(&mut mcu, reg::SR) & (BIF | B2IF), B2IF);
    assert_eq!(TIM1.read(&mut mcu, reg::BDTR) & MOE, 0);
}

/// Without BKCMP1E, or without BKE, COMP1 breaks nothing.
#[test]
fn comp1_breaks_nothing_that_does_not_ask_for_it() {
    for (af1, bdtr) in [(0, BKE | BKP | MOE), (BREAK_BY_COMP1, BKP | MOE)] {
        let mut mcu = chip();
        TIM1.enable(&mut mcu);
        TIM1.set(&mut mcu, &[(AF1, af1), (reg::BDTR, bdtr)]);
        pulse(&mut mcu);
        assert_eq!(TIM1.read(&mut mcu, reg::SR) & BIF, 0);
        assert_eq!(TIM1.read(&mut mcu, reg::BDTR), bdtr);
    }
}

/// The manual does not say how the two sources of a break go together with BKP
/// clear, or with the filter.
#[test]
fn two_sources_of_one_break_need_an_active_high_break_without_a_filter() {
    let low = "a timer break that is active low (BKP, BK2P) with more than one of its pin and \
               the comparators as sources (BKINE, BKCMPxE, BK2INE, BK2CMPxE)";
    let filtered = "the filter of a timer break (BKF, BK2F) with more than one of its pin and the \
                    comparators as sources (BKINE, BKCMPxE, BK2INE, BK2CMPxE)";
    let mut mcu = chip();
    TIM1.enable(&mut mcu);
    let both = BKINE | BREAK_BY_COMP1;
    // What break 2 needs.
    let states = OSSI | OSSR;
    TIM1.set(&mut mcu, &[(AF1, both), (AF2, both), (reg::BDTR, BKP | BK2P)]);
    TIM1.refuses(&mut mcu, reg::BDTR, BKE, low);
    TIM1.refuses(&mut mcu, reg::BDTR, BKE | BKP | 1 << 16, filtered);
    TIM1.refuses(&mut mcu, reg::BDTR, states | BK2E, low);
    TIM1.refuses(&mut mcu, reg::BDTR, states | BK2E | BK2P | 1 << 20, filtered);
    let mut mcu = chip();
    TIM1.enable(&mut mcu);
    TIM1.set(&mut mcu, &[(AF1, BREAK_BY_COMP1), (reg::BDTR, BKE)]);
    TIM1.refuses(&mut mcu, AF1, both, low);
}
