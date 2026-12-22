//! Tests of the input filters, RM0490 rev 6 sections 18.4.3 and 18.4.7, on TIM3
//! of the STM32C031.
//!
//! The bench is that of `tim3_tests.rs`: a counter enabled at cycle 100 with
//! PSC = 0 is at n at cycle 100 + n. The sampling periods here divide the
//! cycles at which the inputs change.

use microsim_core::sim::net::Drive;

use super::slave::{sms, ts};
use super::slave_tests::{drive, external, smcr};
use super::tim3_tests::{bench, refused};
use super::*;

const TI_OWN: u32 = 0b01;

/// ICxF and ETF with fSAMPLING, as CK_INT cycles per sample with CKD = 00,
/// whether fDTS makes it, and N.
const FILTERS: [(u32, u64, bool, u64); 15] = [
    (0b0001, 1, false, 2),
    (0b0010, 1, false, 4),
    (0b0011, 1, false, 8),
    (0b0100, 2, true, 6),
    (0b0101, 2, true, 8),
    (0b0110, 4, true, 6),
    (0b0111, 4, true, 8),
    (0b1000, 8, true, 6),
    (0b1001, 8, true, 8),
    (0b1010, 16, true, 5),
    (0b1011, 16, true, 6),
    (0b1100, 16, true, 8),
    (0b1101, 32, true, 5),
    (0b1110, 32, true, 6),
    (0b1111, 32, true, 8),
];

/// RM0490 rev 6 section 18.4.7: "N consecutive events are needed to validate a
/// transition on the output", sampled at CK_INT or a part of fDTS, which CKD
/// divides (section 18.4.1).
#[test]
fn icxf_delays_an_edge_by_its_samples() {
    for (ckd, divider) in [(0b00, 1), (0b01, 2), (0b10, 4)] {
        for (icf, period, by_dts, count) in FILTERS {
            let period = if by_dts { period * divider } else { period };
            let mut b = bench();
            b.drive(1, Drive::Low, 40).at(50).set(reg::CCMR1, TI_OWN | icf << 4);
            b.set(reg::CCER, CC1E).at(100).set(reg::CR1, CEN | ckd << 8);
            b.drive(1, Drive::High, 1024);
            let captured = 1024 + count * period;
            let case = format!("IC1F {icf:#06b}, CKD {ckd:#04b}");
            assert_eq!(b.at(captured - 1).sr() & CC1IF, 0, "{case}");
            assert_eq!(b.at(captured).sr() & CC1IF, CC1IF, "{case}");
            assert_eq!(u64::from(b.ccr(1)), captured - 100, "{case}");
        }
    }
}

/// RM0490 rev 6 section 18.4.7: with ICxF = 0000, "No filter, sampling is done
/// at fDTS", a quarter of CK_INT with CKD = 10.
#[test]
fn without_a_filter_ckd_sets_the_sampling_clock() {
    let mut b = bench();
    b.drive(1, Drive::Low, 40).at(50).set(reg::CCMR1, TI_OWN).set(reg::CCER, CC1E);
    b.at(100).set(reg::CR1, CEN | 0b10 << 8);
    b.drive(1, Drive::High, 201).drive(1, Drive::Low, 203);
    b.drive(1, Drive::High, 301);
    assert_eq!(b.at(210).sr() & CC1IF, 0, "no sample sees the pulse");
    assert_eq!(b.at(310).ccr(1), 204);
}

/// RM0490 rev 6 section 18.4.7: the samples have to be consecutive, so a filter
/// takes away a shorter pulse, and starts again after a bounce.
#[test]
fn a_filter_takes_away_pulses_shorter_than_its_samples() {
    let mut b = bench();
    // N = 8 at CK_INT.
    b.drive(1, Drive::Low, 40).at(50).set(reg::CCMR1, TI_OWN | 0b0011 << 4);
    b.set(reg::CCER, CC1E).at(100).set(reg::CR1, CEN);
    b.drive(1, Drive::High, 200).drive(1, Drive::Low, 207);
    b.drive(1, Drive::High, 208).drive(1, Drive::Low, 210).drive(1, Drive::High, 211);
    assert_eq!(b.at(218).sr() & CC1IF, 0);
    assert_eq!((b.at(219).sr() & CC1IF, b.ccr(1)), (CC1IF, 119));
    // The pulse that is long enough ends as late as it began.
    b.set(reg::CCER, CC1E | CC1P).drive(1, Drive::Low, 230);
    assert_eq!(b.at(240).ccr(1), 138);
}

/// Samples that miss a glitch between them do not start the count again.
#[test]
fn a_glitch_between_two_samples_is_not_seen() {
    let mut b = bench();
    // N = 6 at fDTS / 8.
    b.drive(1, Drive::Low, 40).at(50).set(reg::CCMR1, TI_OWN | 0b1000 << 4);
    b.set(reg::CCER, CC1E).at(100).set(reg::CR1, CEN);
    b.drive(1, Drive::High, 200).drive(1, Drive::Low, 210).drive(1, Drive::High, 212);
    assert_eq!((b.at(250).sr() & CC1IF, b.ccr(1)), (CC1IF, 148));
}

/// RM0490 rev 6 figure 142: a channel that captures from its neighbour's input
/// has it after the neighbour's filter.
#[test]
fn a_neighbours_input_has_the_neighbours_filter() {
    let mut b = bench();
    b.drive(1, Drive::Low, 40).at(50);
    b.set(reg::CCMR1, TI_OWN | 0b0010 << 4 | (0b10 | 0b0011 << 4) << 8);
    b.set(reg::CCER, cce(2)).at(100).set(reg::CR1, CEN).drive(1, Drive::High, 200);
    assert_eq!(b.at(220).ccr(2), 104);

    let mut b = bench();
    b.drive(1, Drive::Low, 40).at(50).set(reg::CCMR1, 0b10 << 8 | ocm(1, mode::PWM1));
    let what = "timer input capture from the input of a channel with an output mode (CCxS = 10)";
    assert_eq!(b.write(reg::CCER, cce(2)), refused(what));
}

/// RM0490 rev 6 section 18.3.15: for an encoder, "When needed, the input filter
/// can be programmed as well."
#[test]
fn an_encoder_reads_its_inputs_through_their_filters() {
    let mut b = bench();
    b.drive(1, Drive::Low, 40).drive(2, Drive::Low, 40).at(50);
    b.set(reg::CCMR1, 0x3131).set(reg::SMCR, smcr(sms::ENCODER_3, 0));
    b.set(reg::ARR, 99).at(100).set(reg::CR1, CEN);
    for bounce in [200, 202, 204] {
        b.drive(1, Drive::High, bounce).drive(1, Drive::Low, bounce + 1);
    }
    b.drive(1, Drive::High, 206).drive(2, Drive::High, 230);
    assert_eq!((b.at(213).cnt(), b.at(214).cnt()), (0, 1));
    assert_eq!((b.at(237).cnt(), b.at(238).cnt()), (1, 2));
}

/// RM0490 rev 6 section 18.4.3: ETF filters ETR as ICxF does TIx.
#[test]
fn etf_filters_etr() {
    for (etf, period, _, count) in FILTERS {
        let (mut b, etr) = external(smcr(sms::TRIGGER, ts::ETRF) | etf << 8, false);
        drive(&mut b, etr, Drive::High, 1024);
        let started = 1024 + count * period;
        assert_eq!(b.at(started - 1).sr() & TIF, 0, "ETF {etf:#06b}");
        assert_eq!(b.at(started).sr() & TIF, TIF, "ETF {etf:#06b}");
    }
}

/// A pulse that ends at the cycle of the last sample it needs was there for
/// that sample.
#[test]
fn a_filter_samples_the_level_from_before_the_edge() {
    for (end, captured) in [(207, 0), (208, CC1IF)] {
        let mut b = bench();
        b.drive(1, Drive::Low, 40).at(50).set(reg::CCMR1, TI_OWN | 0b0011 << 4);
        b.set(reg::CCER, CC1E).drive(1, Drive::High, 200).drive(1, Drive::Low, end);
        assert_eq!(b.at(220).sr() & CC1IF, captured, "until {end}");
    }
}
