//! Tests of the asymmetric and combined PWM modes, RM0490 rev 6 sections
//! 17.3.12 to 17.3.14 and 17.4.8, on TIM1 of the STM32C031.
//!
//! The bench is that of `tim1_tests.rs`: a counter enabled at cycle 100 with
//! PSC = 0 steps at 101, 102 and so on, so that CNT is n at cycle 100 + n in
//! the first period.

use microsim_core::sim::net::Level;

use super::tim1_tests::{Bench, bench, refused};
use super::*;

/// TIM1 with ARR at `arr` and the active CCR1 to CCR4 at `ccr`, OCxM of
/// channels 1 to 4 at `modes`, and the outputs of channels 1 and 3 on, counting
/// from cycle 100 on with TIMx_CR1 at `cr1`.
fn pwm(cr1: u32, arr: u32, ccr: [u32; 4], modes: [u32; 4]) -> Bench {
    let mut b = bench();
    for (index, ccr) in ccr.into_iter().enumerate() {
        b.set(reg::ccr(index + 1), ccr);
    }
    b.set(reg::ARR, arr).set(reg::BDTR, MOE).set(reg::CR1, cr1);
    b.set(reg::CCMR1, ocm(1, modes[0]) | ocm(2, modes[1]));
    b.set(reg::CCMR2, ocm(3, modes[2]) | ocm(4, modes[3]));
    b.set(reg::CCER, cce(1) | cce(3)).at(100).set(reg::CR1, cr1 | CEN);
    b
}

/// The values of the counter's first `length` cycles from cycle 100 on during
/// which channel n's pin is high, as the number of cycles since 100.
fn high(b: &mut Bench, n: usize, length: u64) -> Vec<u64> {
    let start = b.mcu.cycles();
    (0..length).filter(|cycle| b.at(start + cycle).level(n) == Level::High).collect()
}

/// RM0490 rev 6 section 17.4.8, OCxM 1110: "OC1REF has the same behavior as in
/// PWM mode 1. OC1REFC outputs OC1REF when the counter is counting up, OC2REF
/// when it is counting down", with OC1REFC as figure 94 draws it for ARR = 8,
/// CCR1 = 0 and CCR2 = 8. For CCR3 = 3 and CCR4 = 5 the figure draws OC3REFC as
/// 1111 gives it, though section 17.3.12 has all channels in 1110. The text
/// decides.
#[test]
fn asymmetric_pwm_has_a_compare_register_for_each_direction() {
    let ccr = [0, 8, 3, 5];
    let mut b = pwm(cms::CENTRE_1, 8, ccr, [mode::ASYMMETRIC_1; 4]);
    assert_eq!(high(&mut b, 1, 17), Vec::from_iter(8..16));
    let mut b = pwm(cms::CENTRE_1, 8, ccr, [mode::ASYMMETRIC_1; 4]);
    // Up it is high below 3, and down from 5, cycle 11, on.
    assert_eq!(high(&mut b, 3, 16), [0, 1, 2, 11, 12, 13, 14, 15]);
    let mut b = pwm(cms::CENTRE_1, 8, ccr, [mode::ASYMMETRIC_2; 4]);
    assert_eq!(high(&mut b, 3, 16), Vec::from_iter(3..11), "as figure 94 draws it");
}

/// RM0490 rev 6 section 17.3.12: with channel 1 asymmetric, "it is possible to
/// output either the OC2REF signal on channel 2, or an OC2REFC signal".
#[test]
fn the_other_channel_of_an_asymmetric_one_keeps_its_own_mode() {
    let modes = [mode::ASYMMETRIC_1, mode::PWM1, 0, 0];
    let mut b = pwm(cms::CENTRE_1, 8, [2, 5, 0, 0], modes);
    b.set(reg::CCER, cce(1) | cce(2));
    assert_eq!(high(&mut b, 2, 16), [0, 1, 2, 3, 4, 11, 12, 13, 14, 15]);
    let mut b = pwm(cms::CENTRE_1, 8, [2, 5, 0, 0], modes);
    assert_eq!(high(&mut b, 1, 16), [0, 1, 11, 12, 13, 14, 15]);
}

/// RM0490 rev 6 section 17.4.8, OCxM 1101: "OC1REFC is the logical AND between
/// OC1REF and OC2REF", and 1100: "the logical OR", as figure 95 shows: a pulse
/// from CCR1 to CCR2 with channel 2 in PWM mode 1, and a gap from CCR3 to CCR4
/// with channel 4 in PWM mode 2.
#[test]
fn combined_pwm_is_the_and_or_the_or_of_two_references() {
    let modes = [mode::COMBINED_2, mode::PWM1, mode::COMBINED_1, mode::PWM2];
    let mut b = pwm(0, 9, [2, 5, 6, 8], modes);
    assert_eq!(high(&mut b, 1, 20), [2, 3, 4, 12, 13, 14]);
    let mut b = pwm(0, 9, [2, 5, 6, 8], modes);
    assert_eq!(high(&mut b, 3, 10), [0, 1, 2, 3, 4, 5, 8, 9]);
}

/// RM0490 rev 6 section 17.3.13: the other channel "must be configured in the
/// opposite PWM mode". Firmware sets the two up one after the other, so the
/// model looks as the output is enabled.
#[test]
fn combined_pwm_needs_the_opposite_mode_on_the_other_channel() {
    let what = "timer combined PWM without the opposite PWM mode on the channel's neighbour (OCxM)";
    for (own, other, works) in [
        (mode::COMBINED_1, mode::PWM2, true),
        (mode::COMBINED_1, mode::COMBINED_2, true),
        (mode::COMBINED_2, mode::PWM1, true),
        (mode::COMBINED_1, mode::PWM1, false),
        (mode::COMBINED_2, mode::COMBINED_2, false),
        (mode::COMBINED_1, mode::FROZEN, false),
    ] {
        let mut b = bench();
        b.set(reg::CCMR1, ocm(1, own)).set(reg::CCMR1, ocm(1, own) | ocm(2, other));
        let expected = if works { Ok(()) } else { refused(what) };
        assert_eq!(b.write(reg::CCER, cce(1)), expected, "{own:04b} and {other:04b}");
    }
}

/// RM0490 rev 6 section 17.4.24: with GC5C1 "OC1REFC is the logical AND of
/// OC1REFC and OC5REF", also on "combined PWM signals", and channels without
/// their bit take no notice.
#[test]
fn gc5c_ands_channel_5_with_channels_1_to_3() {
    let modes = [mode::PWM1, 0, mode::COMBINED_1, mode::PWM2];
    for (gc5c, one, three) in [
        (0b000, vec![0, 1, 2, 3, 4, 5], vec![0, 1, 7, 8, 9]),
        (0b001, vec![4, 5], vec![0, 1, 7, 8, 9]),
        (0b100, vec![0, 1, 2, 3, 4, 5], vec![7, 8, 9]),
    ] {
        for (n, expected) in [(1, one), (3, three)] {
            let mut b = bench();
            b.set(reg::CCMR3, ocm(5, mode::PWM2)).set(reg::CCR5, gc5c << 29 | 4);
            assert_eq!(b.read(reg::CCR5), gc5c << 29 | 4);
            b.set(reg::CCR1, 6).set(reg::CCR3, 2).set(reg::CCR4, 7);
            b.set(reg::ARR, 9).set(reg::BDTR, MOE);
            b.set(reg::CCMR1, ocm(1, modes[0]))
                .set(reg::CCMR2, ocm(3, modes[2]) | ocm(4, modes[3]));
            b.set(reg::CCER, cce(1) | cce(3)).at(100).set(reg::CR1, CEN);
            assert_eq!(high(&mut b, n, 10), expected, "GC5C {gc5c:03b}, channel {n}");
        }
    }
}

/// RM0490 rev 6 section 17.4.24: GC5C1 is "preloaded and taken into account
/// after an update event (if preload feature is selected in TIMxCCMR1)", as
/// figure 96 shows.
#[test]
fn gc5c_is_preloaded_with_ocxpe() {
    for (preload, before) in [(0, Level::Low), (OC1PE, Level::High)] {
        let mut b = bench();
        b.set(reg::ARR, 9).set(reg::BDTR, MOE).set(reg::CCER, CC1E);
        b.set(reg::CCMR1, ocm(1, mode::FORCE_ACTIVE) | preload);
        b.at(100).set(reg::CR1, CEN).at(105).set(reg::CCR5, GC5C1);
        assert_eq!(b.at(109).level(1), before, "OC1PE {preload:#x}");
        assert_eq!(b.at(110).level(1), Level::Low, "OC1PE {preload:#x}");
    }
}

/// RM0490 rev 6 figure 87: the dead-time generator takes OC1REFC. A dead-time
/// of 2 delays both edges of a pulse from 2 to 6.
#[test]
fn the_dead_time_follows_the_combined_reference() {
    let mut b = pwm(0, 9, [2, 6, 0, 0], [mode::COMBINED_2, mode::PWM1, 0, 0]);
    b.set(reg::BDTR, MOE | 2).set(reg::CCER, CC1E | CC1NE);
    let levels: Vec<_> = (100..110).map(|at| (b.at(at).levels().0[0], b.levels().1[0])).collect();
    let active = |of: fn(&(Level, Level)) -> Level| {
        (0..10).filter(|&at| of(&levels[at]) == Level::High).collect::<Vec<_>>()
    };
    assert_eq!(active(|levels| levels.0), [4, 5]);
    assert_eq!(active(|levels| levels.1), [0, 1, 8, 9]);
}

/// RM0490 rev 6 section 17.4.2: TRGO carries OC1REFC.
#[test]
fn trgo_carries_the_combined_reference() {
    let mut b = pwm(0, 9, [2, 5, 0, 0], [mode::COMBINED_2, mode::PWM1, 0, 0]);
    b.set(reg::CR2, 0b100 << 4);
    let trgo = b.mcu.nets().find("TIM1_TRGO").unwrap();
    let high = (100..110).filter(|&at| b.at(at).mcu.nets().level(trgo) == Level::High);
    assert_eq!(high.collect::<Vec<_>>(), [102, 103, 104]);
}
