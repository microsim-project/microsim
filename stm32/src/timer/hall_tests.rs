//! Tests of the timer input XOR, of capture from TRC and of the interface to
//! Hall sensors, RM0490 rev 6 sections 17.3.24, 17.3.25 and 18.3.17, on TIM3 of
//! the STM32C031.
//!
//! The bench is that of `tim3_tests.rs`: a counter enabled at cycle 100 with
//! PSC = 0 steps at 101, 102 and so on.

use microsim_core::sim::net::{Drive, Level};

use super::slave::{sms, ts};
use super::slave_tests::smcr;
use super::tim3_tests::{Bench, bench, history, refused};
use super::*;

const TIM14: u32 = 0x4000_2000;
/// CC1S = 11, TRC.
const TRC: u32 = 0b11;
const BOTH_EDGES: u32 = CC1P | CC1NP;

/// TIM3 with CH1 to CH3 low from cycle 40 on, and TI1 their XOR.
fn sensors() -> Bench {
    let mut b = bench();
    for n in 1..=3 {
        b.drive(n, Drive::Low, 40);
    }
    b.at(50).set(reg::CR2, TI1S);
    b
}

/// [`sensors`] as section 17.3.25 sets them up: channel 1 captures from TRC,
/// each edge of TI1 resets the counter, and channel 2 in PWM mode 2 puts a
/// pulse on TRGO after 5 ticks.
fn interface() -> Bench {
    let mut b = sensors();
    b.set(reg::CCMR1, TRC | ocm(2, mode::PWM2)).set(reg::CCR2, 5);
    b.set(reg::CR2, TI1S | 0b101 << 4).set(reg::SMCR, smcr(sms::RESET, ts::TI1F_ED));
    b.set(reg::CCER, CC1E).at(100).set(reg::CR1, CEN);
    b
}

/// RM0490 rev 6 section 18.3.17: TI1S connects "the input filter of channel 1
/// [...] to the output of a XOR gate, combining the three input pins TIMx_CH1
/// to TIMx_CH3", as figure 111 draws it.
#[test]
fn ti1_is_the_xor_of_three_pins() {
    let mut b = sensors();
    b.set(reg::CCMR1, 0b01).set(reg::CCER, CC1E).at(100).set(reg::CR1, CEN);
    // High at 110, low at 120, high at 130, low at 140.
    b.drive(1, Drive::High, 110).drive(2, Drive::High, 120);
    b.drive(3, Drive::High, 130).drive(1, Drive::Low, 140);
    let captured = [115, 125, 135, 145].map(|cycle| b.at(cycle).ccr(1));
    assert_eq!(captured, [10, 10, 30, 30], "a rising edge each time an odd number is high");
}

/// RM0490 rev 6 section 18.4.2: with TI1S clear "The TIMx_CH1 pin is connected
/// to TI1 input" alone, and TI2 is the pin of channel 2 either way.
#[test]
fn only_ti1_is_the_xor() {
    for (cr2, expected) in [(0, [0, 10]), (TI1S, [10, 10])] {
        let mut b = sensors();
        b.set(reg::CR2, cr2).set(reg::CCMR1, 0b01 | 0b01 << 8).set(reg::CCER, cce(1) | cce(2));
        b.at(100).set(reg::CR1, CEN).drive(2, Drive::High, 110).drive(3, Drive::High, 120).at(130);
        assert_eq!([b.ccr(1), b.ccr(2)], expected, "{cr2:#x}");
    }
}

/// A XOR does not change where two of its inputs do at once.
#[test]
fn two_pins_changing_at_once_leave_the_xor() {
    let mut b = sensors();
    b.set(reg::CCMR1, 0b01).set(reg::CCER, CC1E | BOTH_EDGES).at(100).set(reg::CR1, CEN);
    b.drive(1, Drive::High, 110).drive(2, Drive::High, 110).at(120);
    assert_eq!(b.sr() & ccif(1), 0);
}

/// Reading a floating pin is a finding that names the pin, not the XOR.
#[test]
fn a_floating_pin_of_the_xor_is_a_finding() {
    let mut b = bench();
    b.drive(1, Drive::Low, 40).drive(2, Drive::Low, 40).at(50);
    b.set(reg::CR2, TI1S).set(reg::CCMR1, 0b01);
    let fault = b.write(reg::CCER, CC1E).unwrap_err().to_string();
    assert!(fault.contains("TIM3_CH3_IN"), "{fault}");
}

/// RM0490 rev 6 section 17.3.25: "each time one of the 3 inputs toggles, the
/// counter restarts counting from 0", and the captured value "corresponds to
/// the time elapsed between 2 changes on the inputs".
#[test]
fn each_change_of_a_hall_sensor_captures_the_time_since_the_last() {
    let mut b = interface();
    b.drive(1, Drive::High, 150).drive(2, Drive::High, 180).drive(1, Drive::Low, 220);
    assert_eq!((b.at(150).ccr(1), b.cnt()), (50, 0));
    assert_eq!((b.at(180).ccr(1), b.cnt()), (30, 0));
    assert_eq!((b.at(220).ccr(1), b.cnt()), (40, 0));
}

/// RM0490 rev 6 section 17.3.25: channel 2 in PWM mode 2 generates "a positive
/// pulse [...] after a programmed delay", "sent to the advanced-control timer
/// (TIM1) through the TRGO output".
#[test]
fn a_hall_sensor_gives_a_delayed_pulse_on_trgo() {
    let mut b = interface();
    b.drive(1, Drive::High, 150).drive(2, Drive::High, 180).at(200);
    let trgo = b.mcu.nets().find("TIM3_TRGO").unwrap();
    let changes = history(&b.mcu, trgo);
    let expected = [
        (105, Level::High),
        (150, Level::Low),
        (155, Level::High),
        (180, Level::Low),
        (185, Level::High),
    ];
    assert_eq!(changes[changes.len() - 5..], expected);
}

/// RM0490 rev 6 figure 85: TRC joins the capture path after the polarity
/// selection, so that CCxP and CCxNP leave it alone, and before the prescaler
/// ICxPSC.
#[test]
fn capture_from_trc_has_a_prescaler_but_no_polarity() {
    for (ccer, psc, expected) in
        [(CC1P, 0, [10, 20, 30]), (BOTH_EDGES, 0, [10, 20, 30]), (0, 0b01, [0, 20, 20])]
    {
        let mut b = sensors();
        b.set(reg::CCMR1, TRC | psc << 2).set(reg::SMCR, smcr(0, ts::TI1F_ED));
        b.set(reg::CCER, CC1E | ccer).at(100).set(reg::CR1, CEN);
        b.drive(1, Drive::High, 110).drive(1, Drive::Low, 120).drive(1, Drive::High, 130);
        let captured = [115, 125, 135].map(|cycle| b.at(cycle).ccr(1));
        assert_eq!(captured, expected, "CCER {ccer:#x}, ICxPSC {psc}");
    }
}

/// RM0490 rev 6 section 18.4.7: with CCxS = 11 "IC1 is mapped on TRC. This mode
/// is working only if an internal trigger input is selected through TS bit". It
/// needs no slave mode, and OC1 of TIM14 is ITR3 (table 85).
#[test]
fn a_channel_captures_from_an_internal_trigger() {
    let mut b = bench();
    let write = |b: &mut Bench, addr, value| b.mcu.write(addr, Size::Word, value).unwrap();
    write(&mut b, 0x4002_1040, 1 << 15); // RCC_APBENR2: TIM14
    write(&mut b, TIM14 + reg::CCR1, 20);
    write(&mut b, TIM14 + reg::CCMR1, ocm(1, mode::PWM2));
    write(&mut b, TIM14 + reg::CCER, CC1E);
    b.set(reg::SMCR, smcr(sms::DISABLED, 3))
        .set(reg::CCMR1, ccmr_bit(2, TRC))
        .set(reg::CCER, cce(2));
    b.at(100).set(reg::CR1, CEN).at(110);
    write(&mut b, TIM14 + reg::CR1, CEN);
    b.at(140);
    assert_eq!((b.ccr(2), b.cnt(), b.sr() & TIF), (30, 40, 0));
}

/// RM0490 rev 6 section 18.4.7: TRC is an internal trigger, or TI1F_ED as in
/// section 17.3.25, but not TI1FP1, TI2FP2 or ETRF. Table 85 gives TIM3 on the
/// STM32C031 no ITR1.
#[test]
fn capture_from_trc_needs_a_trigger_that_reaches_it() {
    for (trigger, what) in [
        (ts::TI1FP1, "timer input capture from TRC (CCxS = 11) with TS above 00100"),
        (ts::ETRF, "timer input capture from TRC (CCxS = 11) with TS above 00100"),
        (1, "capture from an internal trigger that the timer does not have"),
    ] {
        let mut b = sensors();
        b.set(reg::CCMR1, TRC).set(reg::SMCR, smcr(sms::DISABLED, trigger));
        assert_eq!(b.write(reg::CCER, CC1E), refused(what), "{trigger}");
    }
}

/// RM0490 rev 6 section 18.4.3: TS "must be changed only when they are not used
/// (e.g. when SMS=000) to avoid wrong edge detections at the transition". The
/// manual does not say what a change of TI1S does to an input in use.
#[test]
fn the_inputs_do_not_switch_while_a_channel_captures() {
    let mut b = sensors();
    b.set(reg::CCMR1, TRC).set(reg::SMCR, smcr(sms::DISABLED, ts::TI1F_ED)).set(reg::CCER, CC1E);
    let what = "changing TIMx_SMCR TS in a slave mode or while a channel captures TRC";
    assert_eq!(b.write(reg::SMCR, 0), refused(what));
    let what = "changing TIMx_CR2 TI1S while the timer follows TI1";
    assert_eq!(b.write(reg::CR2, 0), refused(what));
    b.set(reg::CCER, 0);
    assert_eq!(b.write(reg::CR2, 0), Ok(()));
}
