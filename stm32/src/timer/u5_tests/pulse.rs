//! Tests of the pulse on compare and the direction output of the STM32U545's
//! timers.

use super::*;
use crate::timer::slave::sms;

/// The timers with the modes, and the pins of channels 3 and 4.
const TIMERS: [(Timer, [(&str, u32); 2]); 5] = [
    (TIM1, [("PA10", 1), ("PA11", 1)]),
    (TIM2, [("PA2", 1), ("PA3", 1)]),
    (TIM3, [("PB0", 2), ("PB1", 2)]),
    (TIM5, [("PA2", 2), ("PA3", 2)]),
    (TIM8, [("PC8", 3), ("PC9", 3)]),
];

/// CMS for centre-aligned mode 3.
const CENTRE: u32 = 0b11 << 5;

/// OCxM of channels 3 and 4 in TIMx_CCMR2.
fn modes(mode: u32) -> u32 {
    oc1m(mode) | oc1m(mode) << 8
}

/// TIMx_ECR for a pulse of `pw` units of 2^`prescaler` cycles.
fn width(pw: u32, prescaler: u32) -> u32 {
    prescaler << 24 | pw << 16
}

/// `timer` with a pulse on channels 3 and 4 as `ecr` has it, at the values
/// `ccr` of a counter with the period 1000. Returns their nets.
fn pulses(
    mcu: &mut Standalone,
    (timer, pins): (Timer, [(&str, u32); 2]),
    ecr: u32,
    [ccr3, ccr4]: [u32; 2],
) -> [NetId; 2] {
    timer.enable(mcu);
    let nets = pins.map(|(pad, af)| alternate(mcu, pad, af));
    let settings = [
        (reg::ARR, 999),
        (reg::ccr(3), ccr3),
        (reg::ccr(4), ccr4),
        (reg::CCMR2, modes(mode::PULSE_ON_COMPARE)),
        (reg::CCER, CC1E << 8 | CC1E << 12),
        (0x58, ecr),
    ];
    timer.set(mcu, &settings);
    if timer.base == TIM1.base || timer.base == TIM8.base {
        timer.set(mcu, &[(reg::BDTR, MOE)]);
    }
    assert_eq!(timer.read(mcu, 0x58), ecr);
    timer.set(mcu, &[(reg::CR1, CEN)]);
    nets
}

/// The widths of the full highs and lows of `net` over the next 3 ms.
fn shape(mcu: &mut Standalone, net: NetId) -> Vec<(u64, Level)> {
    let start = mcu.sim.now();
    pass(mcu, Time::from_ms(3));
    widths(mcu, net, start)
}

/// Check that `net` is high for `high` cycles of each period of 1000.
#[track_caller]
fn assert_pulses(mcu: &mut Standalone, net: NetId, high: u64) {
    let shape = shape(mcu, net);
    assert!(shape.len() > 6, "{shape:?}");
    for (width, level) in shape {
        assert_eq!(width, if level == Level::High { high } else { 1000 - high });
    }
}

/// RM0456 rev 7 section 54.3.24: "A signal with a programmable pulsewidth
/// generated when the counter value equals a given compare value", of "tPW =
/// PW\[7:0\] x tPWG where tPWG = (2(PWPRSC\[2:0\])) x ttim_ker_ck".
#[test]
fn a_match_gives_a_pulse_of_the_width_in_ecr() {
    for with_pins in TIMERS {
        for (pw, prescaler, high) in [(1, 0, 1), (200, 0, 200), (0xFF, 1, 510), (3, 7, 384)] {
            for channel in 0..2 {
                let mut mcu = chip();
                let ecr = width(pw, prescaler);
                let nets = pulses(&mut mcu, with_pins, ecr, [100, 100]);
                assert_pulses(&mut mcu, nets[channel], high);
            }
        }
    }
}

/// The pulse starts at the match, which sets CCxIF.
#[test]
fn the_pulse_starts_at_the_match() {
    let mut mcu = chip();
    let start = mcu.sim.now();
    let [net, _] = pulses(&mut mcu, TIMERS[1], width(50, 0), [100, 2000]);
    pass(&mut mcu, Time::from_us(1000));
    let high = edges(&mcu, net, start).into_iter().find(|&(_, level)| level == Level::High);
    let mut mcu = chip();
    let start = mcu.sim.now();
    let [net, _] = pulses(&mut mcu, TIMERS[1], width(50, 0), [100, 2000]);
    // PWM mode 2 rises at the match too.
    TIM2.set(&mut mcu, &[(reg::CCMR2, oc1m(mode::PWM2))]);
    pass(&mut mcu, Time::from_us(1000));
    let rises: Vec<_> = edges(&mcu, net, start).into_iter().collect();
    assert_eq!(rises.iter().find(|&&(_, level)| level == Level::High).copied(), high);
}

/// tim_ker_ck is the timer's clock, of two cycles of HCLK with PPRE1 at 4.
#[test]
fn the_width_counts_the_clock_of_the_timer() {
    let mut mcu = chip();
    mcu.write(RCC_CFGR2, Size::Word, 0b101 << 4).unwrap();
    let [net, _] = pulses(&mut mcu, TIMERS[1], width(30, 1), [100, 100]);
    let shape = shape(&mut mcu, net);
    assert!(shape.contains(&(120, Level::High)) && shape.contains(&(1880, Level::Low)));
}

/// Without a width, a pulse has none.
#[test]
fn a_width_of_zero_gives_no_pulse() {
    let mut mcu = chip();
    let [net, _] = pulses(&mut mcu, TIMERS[1], 0, [100, 100]);
    assert_eq!(shape(&mut mcu, net), []);
    assert_eq!(mcu.nets().level(net), Level::Low);
}

/// RM0456 rev 7 section 54.3.24, figure 567: "a new trigger while the pulse is
/// ongoing, causes the pulse to be extended". The mode is for "edge and center
/// aligned counting modes": there the counter matches 400 twice, 200 cycles
/// apart.
#[test]
fn another_match_extends_the_pulse() {
    for (pw, shape_of) in [
        (
            50,
            [(50, Level::High), (150, Level::Low), (50, Level::High), (750, Level::Low)].as_slice(),
        ),
        (250, [(450, Level::High), (550, Level::Low)].as_slice()),
    ] {
        let mut mcu = chip();
        let [net, _] = pulses(&mut mcu, TIMERS[1], width(pw, 0), [400, 400]);
        let settings = [(reg::CR1, 0), (reg::ARR, 500), (reg::EGR, UG), (reg::CR1, CENTRE | CEN)];
        TIM2.set(&mut mcu, &settings);
        let widths = shape(&mut mcu, net);
        let first = widths.iter().position(|width| *width == shape_of[0]).unwrap();
        // The first pulse has no whole period before it.
        for (at, width) in widths[first..].iter().enumerate().take(8) {
            assert_eq!(*width, shape_of[at % shape_of.len()], "{widths:?}");
        }
    }
}

/// RM0456 rev 7 section 54.3.24, figure 568: "if the two triggers are
/// overlapping, the pulse width related to the first arriving trigger is
/// extended (because of the retrigger), while the pulse width of the last
/// arriving trigger is correct".
#[test]
fn channels_3_and_4_share_the_generator() {
    for (ccr4, first) in [(130, 80), (200, 50), (150, 50)] {
        for which in 0..2 {
            let mut mcu = chip();
            let nets = pulses(&mut mcu, TIMERS[1], width(50, 0), [100, ccr4]);
            assert_pulses(&mut mcu, nets[which], [first, 50][which]);
        }
    }
}

/// The manual does not say what a new width does to a pulse under way.
#[test]
fn a_new_width_during_a_pulse_is_a_fault() {
    let mut mcu = chip();
    pulses(&mut mcu, TIMERS[1], width(0xFF, 1), [100, 100]);
    pass(&mut mcu, Time::from_us(50));
    let what = "changing the width of a timer's pulse on compare (TIMx_ECR) during a pulse";
    TIM2.refuses(&mut mcu, 0x58, width(1, 0), what);
    TIM2.set(&mut mcu, &[(0x58, width(0xFF, 1))]);
    pass(&mut mcu, Time::from_us(130));
    TIM2.set(&mut mcu, &[(0x58, width(1, 0))]);
}

/// A channel that comes to the mode with OCxREF high starts low, as nothing
/// has set the generator's output.
#[test]
fn the_pulse_on_compare_starts_low() {
    let mut mcu = chip();
    let [net, _] = pulses(&mut mcu, TIMERS[1], width(50, 0), [2000, 2000]);
    for (mode, level) in [(mode::FORCE_ACTIVE, Level::High), (mode::PULSE_ON_COMPARE, Level::Low)] {
        TIM2.set(&mut mcu, &[(reg::CCMR2, modes(mode))]);
        pass(&mut mcu, Time::from_us(1));
        assert_eq!(mcu.nets().level(net), level);
    }
}

/// RM0456 rev 7 section 54.3.26: "a direction signal out of the timer, on the
/// tim_oc3n and tim_oc4 output signals (copy of the DIR bit)", such as "to have
/// a signal indicating the up/down phases in center-aligned PWM mode".
#[test]
fn a_channel_gives_the_direction() {
    for (timer, pins) in TIMERS {
        for net in 0..2 {
            let mut mcu = chip();
            let nets = pulses(&mut mcu, (timer, pins), 0, [100, 100]);
            let settings = [
                (reg::CR1, 0),
                (reg::CCMR2, modes(mode::DIRECTION)),
                (reg::ARR, 500),
                (reg::EGR, UG),
                (reg::CR1, CENTRE | CEN),
            ];
            timer.set(&mut mcu, &settings);
            assert_pulses(&mut mcu, nets[net], 500);
        }
    }
    let mut mcu = chip();
    TIM1.enable(&mut mcu);
    let net = alternate(&mut mcu, "PB1", 1);
    let settings = [
        (reg::CCMR2, modes(mode::DIRECTION)),
        (reg::CCER, CC1NE << 8),
        (reg::ARR, 500),
        (reg::BDTR, MOE),
        (reg::CR1, CENTRE | CEN),
    ];
    TIM1.set(&mut mcu, &settings);
    assert_pulses(&mut mcu, net, 500);
}

/// The direction output is a copy of DIR, also of one that firmware writes.
#[test]
fn the_direction_output_follows_a_write_of_dir() {
    let mut mcu = chip();
    let [_, net] = pulses(&mut mcu, TIMERS[1], 0, [100, 100]);
    TIM2.set(&mut mcu, &[(reg::CR1, 0), (reg::CCMR2, modes(mode::DIRECTION))]);
    for (cr1, level) in [(DIR, Level::High), (0, Level::Low)] {
        TIM2.set(&mut mcu, &[(reg::CR1, cr1)]);
        pass(&mut mcu, Time::from_us(1));
        assert_eq!(mcu.nets().level(net), level);
    }
}

/// RM0456 rev 7 section 54.3.24: the mode is for "any slave mode selection,
/// including encoder modes", and section 54.3.26 has the direction output for
/// "monitoring the counting direction (or rotation direction)".
#[test]
fn an_encoder_gives_pulses_and_its_direction() {
    let mut mcu = chip();
    let bench = mcu.sim.component_add("bench", None);
    mcu.sim.rails_set(bench, mcu.rails);
    let drivers = ["PA0", "PA1"].map(|pad| {
        let net = alternate(&mut mcu, pad, 1);
        mcu.nets_mut().driver_add(net, bench, Electrical::PLACEHOLDER)
    });
    for driver in drivers {
        mcu.drive(driver, Drive::Low);
    }
    pass(&mut mcu, Time::from_us(1));
    let [pulse, direction] = pulses(&mut mcu, TIMERS[1], width(40, 0), [2, 0]);
    let ccmr2 = oc1m(mode::PULSE_ON_COMPARE) | oc1m(mode::DIRECTION) << 8;
    let settings = [(reg::CR1, 0), (reg::CNT, 0), (reg::CCMR2, ccmr2), (reg::CCMR1, 1 << 8 | 1)];
    TIM2.set(&mut mcu, &settings);
    TIM2.set(&mut mcu, &[(reg::SMCR, sms::ENCODER_3), (reg::CR1, CEN)]);
    let start = mcu.sim.now();
    let mut levels = [false; 2];
    let mut directions = Vec::new();
    for index in [0, 1, 0, 0, 1, 0] {
        levels[index] = !levels[index];
        mcu.drive(drivers[index], if levels[index] { Drive::High } else { Drive::Low });
        pass(&mut mcu, Time::from_us(20));
        directions.push(mcu.nets().level(direction) == Level::High);
    }
    assert_eq!(directions, [false, false, false, true, true, true]);
    // At 2 on the way up and on the way down.
    let highs = widths(&mcu, pulse, start).into_iter().filter(|&(_, level)| level == Level::High);
    assert_eq!(highs.map(|(width, _)| width).collect::<Vec<_>>(), [40, 40]);
}

/// The manual does not say when an OCREF clear ends in these modes.
#[test]
fn the_ocref_clear_of_the_modes_is_refused() {
    let what = "the OCREF clear of a timer channel with a pulse on compare or the direction \
                (TIMx_CCMR2 OCxCE)";
    for mode in [mode::PULSE_ON_COMPARE, mode::DIRECTION] {
        for shift in [0, 8] {
            let mut mcu = chip();
            TIM2.enable(&mut mcu);
            // OCCS has ETRF clear OCREF.
            TIM2.set(&mut mcu, &[(reg::SMCR, OCCS)]);
            TIM2.refuses(&mut mcu, reg::CCMR2, (OC1CE | oc1m(mode)) << shift, what);
        }
    }
}
