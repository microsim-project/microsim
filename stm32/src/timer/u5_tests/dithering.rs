//! Tests of the dithering of the STM32U545's timers.

use super::*;
use crate::timer::slave::{sms, ts};

/// RM0456 rev 7 table 545: the 16 periods of each value of the four LSBs, with
/// an x for "+1".
const EDGE_ALIGNED: [&str; 16] = [
    "................",
    "x...............",
    "x.......x.......",
    "x...x...x.......",
    "x...x...x...x...",
    "x.x.x...x...x...",
    "x.x.x...x.x.x...",
    "x.x.x.x.x.x.x...",
    "x.x.x.x.x.x.x.x.",
    "xxx.x.x.x.x.x.x.",
    "xxx.x.x.xxx.x.x.",
    "xxx.xxx.xxx.x.x.",
    "xxx.xxx.xxx.xxx.",
    "xxxxxxx.xxx.xxx.",
    "xxxxxxx.xxxxxxx.",
    "xxxxxxxxxxxxxxx.",
];

/// Table 546: the up and down phases of 8 periods.
const CENTRE_ALIGNED: [&str; 16] = [
    ".. .. .. .. .. .. .. ..",
    "x. .. .. .. .. .. .. ..",
    "x. .. .. .. x. .. .. ..",
    "x. .. x. .. x. .. .. ..",
    "x. .. x. .. x. .. x. ..",
    "x. x. x. .. x. .. x. ..",
    "x. x. x. .. x. x. x. ..",
    "x. x. x. x. x. x. x. ..",
    "x. x. x. x. x. x. x. x.",
    "xx x. x. x. x. x. x. x.",
    "xx x. x. x. xx x. x. x.",
    "xx x. xx x. xx x. x. x.",
    "xx x. xx x. xx x. xx x.",
    "xx xx xx x. xx x. xx x.",
    "xx xx xx x. xx xx xx x.",
    "xx xx xx xx xx xx xx x.",
];

const CENTRE: u32 = 0b01 << 5;

/// The LSBs' addition in each place of a row of a table.
fn additions(row: &str) -> Vec<u64> {
    row.chars().filter(|&place| place != ' ').map(|place| u64::from(place == 'x')).collect()
}

/// A value of the integer part `integer` and of `fraction` sixteenths.
fn value(integer: u32, fraction: usize) -> u32 {
    integer << 4 | fraction as u32
}

/// The widths of the levels of TIM2's channel 1 in PWM mode 1, from the first
/// that is whole, which is low, with dithering and TIMx_CR1 at `cr1`.
fn pwm_widths(cr1: u32, arr: u32, ccr: u32, time: Time) -> Vec<u64> {
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    let net = alternate(&mut mcu, "PA0", 1);
    TIM2.set(&mut mcu, &[(reg::CR1, DITHEN | cr1), (reg::ARR, arr)]);
    pwm(TIM2, &mut mcu, 1, ccr, CC1E);
    let start = mcu.sim.now();
    TIM2.set(&mut mcu, &[(reg::EGR, UG), (reg::CR1, DITHEN | cr1 | CEN)]);
    pass(&mut mcu, time);
    let widths = widths(&mcu, net, start);
    let low = widths.iter().position(|&(_, level)| level == Level::Low).unwrap();
    widths[low..].iter().map(|&(width, _)| width).collect()
}

/// RM0456 rev 7 section 54.3.13: "This applies to both the CCR (for duty cycle
/// resolution increase) and ARR (for PWM frequency resolution increase)."
#[test]
fn dithering_adds_to_the_periods_that_table_545_has() {
    for (fraction, row) in EDGE_ALIGNED.into_iter().enumerate() {
        let adds = additions(row);
        for (arr, ccr) in [(fraction, 0), (0, fraction), (6, fraction)] {
            let period = |index: usize| 41 + additions(EDGE_ALIGNED[arr])[index % 16];
            let high = |index: usize| 20 + if ccr == 0 { 0 } else { adds[index % 16] };
            // 40 periods of 41 cycles or 42 take 410 us and more.
            let widths = pwm_widths(ARPE, value(40, arr), value(20, ccr), Time::from_us(450));
            for (index, pair) in widths.chunks(2).take(36).enumerate() {
                let expected = [period(index) - high(index), high(index + 1)];
                assert_eq!(pair, expected, "ARR {arr}, CCR1 {ccr}, period {index}");
            }
            assert!(widths.len() > 72);
        }
    }
}

/// RM0456 rev 7 section 54.3.13: "the dithering pattern is applied over eight
/// consecutive PWM periods, considering the up and down counting phases".
#[test]
fn dithering_adds_to_the_phases_that_table_546_has() {
    for (fraction, row) in CENTRE_ALIGNED.into_iter().enumerate() {
        let adds = additions(row);
        let phase = |index: usize| 20 + adds[index % 16];
        let widths = pwm_widths(CENTRE, value(40, 0), value(20, fraction), Time::from_us(450));
        for (index, &width) in widths.iter().take(36).enumerate() {
            // The low from a phase up to the one down, or the high from that
            // to the next up.
            let both = phase(index) + phase(index + 1);
            let expected = if index % 2 == 0 { 80 - both } else { both };
            assert_eq!(width, expected, "{fraction}, phase {index}");
        }
        assert!(widths.len() > 36);
    }
}

/// Each timer dithers its period, counting up and down: 16 periods of 100
/// cycles and 8 of a cycle more are 1608 cycles.
#[test]
fn every_timer_of_the_u545_dithers() {
    for timer in [TIM1, TIM2, TIM3, TIM4, TIM5, TIM6, TIM7, TIM8, TIM15, TIM16, TIM17] {
        let down = [TIM6, TIM7, TIM15, TIM16, TIM17].iter().all(|other| other.base != timer.base);
        for dir in if down { [0, DIR].as_slice() } else { &[0] } {
            for (fraction, expected) in [(8, 0), (0, 16)] {
                let mut mcu = chip();
                timer.enable(&mut mcu);
                timer.set(&mut mcu, &[(reg::CR1, DITHEN | dir), (reg::ARR, value(99, fraction))]);
                timer.set(&mut mcu, &[(reg::EGR, UG), (reg::CR1, DITHEN | dir | CEN)]);
                // Two rounds of the pattern.
                pass(&mut mcu, Time::from_us(804));
                let cnt = timer.read(&mut mcu, reg::CNT);
                let ahead = if *dir != 0 { 100 - cnt } else { cnt };
                assert!((expected..expected + 4).contains(&ahead), "{} {cnt}", timer.name);
            }
        }
    }
}

/// RM0456 rev 7 section 54.6.16, of a channel that captures: "The register
/// holds the capture in CCR1\[19:4\]. The CCR1\[3:0\] bits are reset." Section
/// 54.6.12: TIMx_CNT "only holds the non-dithered part".
#[test]
fn a_capture_has_no_fraction() {
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    let settings = [
        (reg::CR1, DITHEN),
        (reg::ARR, value(1000, 5)),
        (reg::CNT, 321),
        (reg::CCMR1, 0b11),
        (reg::CCER, CC1E),
        // CC1G.
        (reg::EGR, 1 << 1),
    ];
    TIM2.set(&mut mcu, &settings);
    assert_eq!(TIM2.read(&mut mcu, reg::CNT), 321);
    assert_eq!(TIM2.read(&mut mcu, reg::CCR1), 321 << 4);
}

/// RM0456 rev 7 sections 54.3.13 and 55.4.10: "The maximum TIMx_ARR and
/// TIMxCCRy values are limited to 0xFFFEF in dithering mode", and to
/// 0xFFFFFFEF for 32 bits. Section 54.6.14: "The counter is blocked while the
/// autoreload value is null."
#[test]
fn dithering_has_a_highest_value() {
    let above = "a TIMx_ARR or TIMx_CCRx above the limit of dithering";
    for (timer, highest) in [(TIM1, 0xF_FFEF), (TIM15, 0xF_FFEF), (TIM2, 0xFFFF_FFEF)] {
        let mut mcu = chip();
        timer.enable(&mut mcu);
        timer.set(&mut mcu, &[(reg::CR1, DITHEN)]);
        if timer.base == TIM2.base {
            // TIMx_ARR's reset value (section 55.5.14).
            timer.refuses(&mut mcu, reg::CR1, DITHEN | CEN, above);
        }
        for register in [reg::ARR, reg::CCR1] {
            timer.refuses(&mut mcu, register, highest + 1, above);
            timer.set(&mut mcu, &[(register, highest)]);
            assert_eq!(timer.read(&mut mcu, register), highest);
        }
        let blocked = "a timer auto-reload value of 0, which blocks the counter";
        timer.refuses(&mut mcu, reg::ARR, 0xF, blocked);
    }
}

/// RM0456 rev 7 section 54.6.14: "Non-dithering mode (DITHEN = 0): The register
/// holds the autoreload value", which has 16 bits, and section 54.6.16: "The
/// CCR1\[19:16\] bits are reset."
#[test]
fn bits_19_to_16_need_dithering() {
    let arr = "bits 19:16 of TIMx_ARR, which a timer uses for dithering alone";
    let ccr = "bits 19:16 of TIMx_CCRx, which a timer uses for dithering alone";
    let mut mcu = chip();
    for timer in [TIM1, TIM6, TIM16] {
        timer.enable(&mut mcu);
        timer.refuses(&mut mcu, reg::ARR, 1 << 16, arr);
    }
    // CCR1 and, at 0x4C, CCR6.
    for register in [reg::CCR1, 0x4C] {
        TIM1.refuses(&mut mcu, register, 1 << 19, ccr);
        TIM1.set(&mut mcu, &[(reg::ARR, 0x100), (reg::CR1, DITHEN), (register, 1 << 19)]);
        TIM1.refuses(&mut mcu, reg::CR1, 0, ccr);
        TIM1.set(&mut mcu, &[(register, 0)]);
        TIM1.set(&mut mcu, &[(reg::ARR, 1 << 16)]);
        TIM1.refuses(&mut mcu, reg::CR1, 0, arr);
        TIM1.set(&mut mcu, &[(reg::ARR, 0x100), (reg::CR1, 0)]);
    }
}

/// The APB bridge copies a halfword into both halves (RM0456 rev 7 section
/// 2.1.12), of which dithering has ARR and CCRx keep bits 19:16.
#[test]
fn a_halfword_reaches_the_bits_of_dithering() {
    let mut mcu = chip();
    TIM1.enable(&mut mcu);
    TIM1.set(&mut mcu, &[(reg::ARR, 0x100), (reg::CR1, DITHEN)]);
    for register in [reg::ARR, reg::CCR2] {
        mcu.write(TIM1.base + register, Size::Half, 0x1234).unwrap();
        assert_eq!(TIM1.read(&mut mcu, register), 0x4_1234);
    }
}

/// RM0456 rev 7 section 54.6.1: "The DITHEN bit can only be modified when CEN
/// bit is reset." Section 54.3.13, on clearing it: "CEN and ARPE bits must be
/// reset" first.
#[test]
fn dithen_changes_in_the_sequence_of_the_manual() {
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    let running = "changing TIMx_CR1 DITHEN while the counter runs";
    TIM2.set(&mut mcu, &[(reg::ARR, value(100, 0)), (reg::CR1, CEN)]);
    TIM2.refuses(&mut mcu, reg::CR1, DITHEN | CEN, running);
    TIM2.set(&mut mcu, &[(reg::CR1, 0), (reg::EGR, UG), (reg::CR1, DITHEN | ARPE | CEN)]);
    TIM2.refuses(&mut mcu, reg::CR1, ARPE | CEN, running);
    TIM2.set(&mut mcu, &[(reg::CR1, DITHEN | ARPE)]);
    TIM2.refuses(&mut mcu, reg::CR1, 0, "clearing TIMx_CR1 DITHEN while ARPE is set");
    TIM2.set(&mut mcu, &[(reg::CR1, DITHEN), (reg::CR1, ARPE)]);
    assert_eq!(TIM2.read(&mut mcu, reg::CR1), ARPE);
}

/// What the manual does not describe dithering with.
#[test]
fn dithering_refuses_what_restarts_the_counter() {
    let restarts = "a timer's dithering with a slave mode that resets the counter or an encoder \
                    mode";
    let pulse = "a timer's dithering with a retriggerable one-pulse mode";
    let dithered = "a dithered TIMx_ARR in centre-aligned mode";
    for (offset, value, what) in [
        (reg::SMCR, ts::TI1FP1 << 4 | sms::RESET, restarts),
        (reg::SMCR, 1 << 16 | ts::TI1FP1 << 4, restarts),
        (reg::SMCR, sms::ENCODER_3, restarts),
        (reg::CCMR1, oc1m(mode::RETRIGGERABLE_2), pulse),
        (reg::CR1, CENTRE | DITHEN | CEN, dithered),
    ] {
        let mut mcu = chip();
        TIM2.enable(&mut mcu);
        TIM2.set(&mut mcu, &[(reg::ARR, 0x105), (reg::CR1, DITHEN)]);
        TIM2.refuses(&mut mcu, offset, value, what);
    }
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    TIM2.set(&mut mcu, &[(reg::ARR, 0x100), (reg::CR1, CENTRE | DITHEN)]);
    TIM2.refuses(&mut mcu, reg::ARR, 0x105, dithered);
}

/// A trigger that starts the counter meets the same checks as CEN: here TIM3's
/// TRGO, ITR2 of TIM2 (RM0456 rev 7 table 563), with UG in TIM3.
#[test]
fn a_trigger_cannot_start_a_timer_above_the_limit() {
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    TIM3.enable(&mut mcu);
    let itr2 = 0b010 << 4;
    TIM2.set(&mut mcu, &[(reg::CR1, DITHEN), (reg::SMCR, itr2), (reg::SMCR, itr2 | sms::TRIGGER)]);
    TIM3.set(&mut mcu, &[(reg::EGR, UG)]);
    let time = mcu.sim.now() + Time::from_us(5);
    let what = "a TIMx_ARR or TIMx_CCRx above the limit of dithering";
    assert_eq!(mcu.advance_to(time).map(drop), refusal_of("TIM2", what));
}

/// The preload registers of ARR and CCRx act at the update event, with their
/// fractions, and without preload they act at once.
#[test]
fn a_dithered_value_can_be_preloaded() {
    for (arpe, second) in [(ARPE, 100), (0, 50)] {
        let mut mcu = chip();
        TIM3.enable(&mut mcu);
        TIM3.set(&mut mcu, &[(reg::CR1, DITHEN | arpe), (reg::ARR, value(99, 0)), (reg::EGR, UG)]);
        TIM3.set(&mut mcu, &[(reg::CR1, DITHEN | arpe | CEN), (reg::ARR, value(49, 0))]);
        TIM3.set(&mut mcu, &[(reg::SR, 0)]);
        // Past 50 cycles, and before 100.
        pass(&mut mcu, Time::from_us(18));
        assert_eq!(TIM3.read(&mut mcu, reg::SR) & UIF != 0, second == 50);
    }
}

/// UG, which restarts the counter, restarts the pattern in the model, with an
/// update event or without one.
#[test]
fn ug_restarts_the_pattern() {
    for udis in [0, UDIS] {
        let mut mcu = chip();
        TIM2.enable(&mut mcu);
        let net = alternate(&mut mcu, "PA0", 1);
        // One of 16 periods has 42 cycles, the first.
        TIM2.set(&mut mcu, &[(reg::CR1, DITHEN), (reg::ARR, value(40, 1))]);
        pwm(TIM2, &mut mcu, 1, value(20, 0), CC1E);
        let cr1 = DITHEN | udis | CEN;
        TIM2.set(&mut mcu, &[(reg::EGR, UG), (reg::CR1, cr1)]);
        pass(&mut mcu, Time::from_us(50));
        let start = mcu.sim.now();
        TIM2.set(&mut mcu, &[(reg::EGR, UG)]);
        pass(&mut mcu, Time::from_us(50));
        let edges = edges(&mcu, net, start).into_iter();
        let falls: Vec<_> = edges.filter(|&(_, level)| level == Level::Low).collect();
        let periods: Vec<_> = falls.windows(2).map(|pair| pair[1].0 - pair[0].0).collect();
        assert_eq!(periods[..3], [42, 41, 41], "{udis}");
    }
}

/// An ARR that starts to act below CNT would have the counter run past it: at
/// the end of its preload, or as DITHEN takes its low bits for a fraction.
#[test]
fn an_arr_that_comes_to_be_below_cnt_is_a_fault() {
    let what = "TIMx_ARR set below TIMx_CNT without preload";
    let mut mcu = chip();
    TIM2.enable(&mut mcu);
    TIM2.set(&mut mcu, &[(reg::ARR, 1000), (reg::CNT, 500)]);
    TIM2.refuses(&mut mcu, reg::CR1, DITHEN, what);
    TIM2.set(&mut mcu, &[(reg::CR1, ARPE), (reg::ARR, 100)]);
    TIM2.refuses(&mut mcu, reg::CR1, 0, what);
}

/// A preloaded CCRx acts once OCxPE is clear, and counts before that for what
/// the timer keeps without dithering.
#[test]
fn a_dithered_ccr_leaves_its_preload() {
    let mut mcu = chip();
    TIM1.enable(&mut mcu);
    let net = alternate(&mut mcu, "PA8", 1);
    TIM1.set(&mut mcu, &[(reg::ARR, 0x100), (reg::CR1, DITHEN), (reg::BDTR, MOE)]);
    pwm(TIM1, &mut mcu, 1, 0, CC1E);
    TIM1.set(&mut mcu, &[(reg::CCR1, 1 << 19)]);
    let what = "bits 19:16 of TIMx_CCRx, which a timer uses for dithering alone";
    TIM1.refuses(&mut mcu, reg::CR1, 0, what);
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(mcu.nets().level(net), Level::Low);
    TIM1.set(&mut mcu, &[(reg::CCMR1, oc1m(mode::PWM1))]);
    pass(&mut mcu, Time::from_us(1));
    assert_eq!(mcu.nets().level(net), Level::High);
}
