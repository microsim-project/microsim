//! Tests of one-pulse mode, RM0490 rev 6 sections 17.3.20, 17.4.1 and 17.4.8,
//! on TIM3 of the STM32C031.
//!
//! The bench is that of `tim3_tests.rs`: a counter enabled at cycle 100 with
//! PSC = 0 steps at 101, 102 and so on.

use microsim_core::sim::net::{Drive, Level};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::slave::{sms, ts};
use super::slave_tests::smcr;
use super::tim3_tests::{Bench, bench, refused};
use super::*;

/// RCC_APBENR1, whose bit 1 clocks TIM3.
const APBENR1: u32 = 0x4002_103C;

/// TIM3 with ARR at `arr`, and TIMx_CCR1 at 3 on channel 1 in PWM mode 2 with
/// `fast`, OC1FE or 0. A rising edge on TI2 is the trigger of slave mode `sms`.
fn on_trigger(sms: u32, arr: u32, fast: u32) -> Bench {
    let mut b = bench();
    b.drive(2, Drive::Low, 40).at(50);
    b.set(reg::ARR, arr).set(reg::CCR1, 3);
    b.set(reg::CCMR1, ocm(1, mode::PWM2) | fast | ccmr_bit(2, 0b01));
    b.set(reg::CCER, cce(1)).set(reg::SMCR, smcr(sms, ts::TI2FP2)).set(reg::CR1, OPM);
    b
}

/// RM0490 rev 6 section 17.4.1: with OPM set the "Counter stops counting at the
/// next update event (clearing the bit CEN)". Section 17.3.20: that is "when
/// the counter rolls over from the auto-reload value back to 0". The clock tree
/// is free of the timer then, so that RCC can switch its clock off.
#[test]
fn a_one_pulse_counter_stops_at_the_update_event() {
    let mut b = bench();
    b.set(reg::ARR, 9).at(100).set(reg::CR1, OPM | CEN);
    assert_eq!(b.at(109).cnt(), 9);
    assert_eq!(b.read(reg::CR1), OPM | CEN);
    assert_eq!((b.at(110).cnt(), b.uif()), (0, UIF));
    assert_eq!((b.at(150).cnt(), b.read(reg::CR1)), (0, OPM));
    assert_eq!(b.mcu.write(APBENR1, Size::Word, 0), Ok(()));
}

/// RM0490 rev 6 section 17.4.1: the counter can be started again, and counts a
/// whole prescaler period first.
#[test]
fn a_one_pulse_counter_starts_again_when_cen_is_set() {
    let mut b = bench();
    b.set(reg::PSC, 4).set(reg::EGR, UG).set(reg::ARR, 1);
    b.at(100).set(reg::CR1, OPM | CEN);
    assert_eq!((b.at(110).cnt(), b.read(reg::CR1)), (0, OPM));
    b.at(200).set(reg::CR1, OPM | CEN);
    assert_eq!((b.at(204).cnt(), b.at(205).cnt()), (0, 1));
    assert_eq!(b.at(210).read(reg::CR1), OPM);
}

/// RM0490 rev 6 section 17.4.1: UDIS disables the update event, at which the
/// counter would stop.
#[test]
fn without_an_update_event_a_one_pulse_counter_runs_on() {
    let mut b = bench();
    b.set(reg::ARR, 9).at(100).set(reg::CR1, OPM | UDIS | CEN);
    assert_eq!((b.at(115).cnt(), b.read(reg::CR1) & CEN), (5, CEN));
}

/// RM0490 rev 6 section 17.4.1: the counter stops "at the next update event",
/// and section 17.4.6 has UG "generate an update of the registers".
#[test]
fn an_update_by_software_stops_a_one_pulse_counter() {
    let mut b = bench();
    b.at(100).set(reg::CR1, OPM | CEN).at(120).set(reg::EGR, UG);
    assert_eq!((b.at(140).cnt(), b.read(reg::CR1)), (0, OPM));
}

/// RM0490 rev 6 section 18.3.2: counting down, the underflow is the update
/// event, and reloads the counter.
#[test]
fn a_one_pulse_counter_counting_down_stops_at_the_auto_reload_value() {
    let mut b = bench();
    b.set(reg::ARR, 9).set(reg::CR1, OPM | DIR).set(reg::EGR, UG);
    b.at(100).set(reg::CR1, OPM | DIR | CEN);
    assert_eq!((b.at(109).cnt(), b.at(110).cnt()), (0, 9));
    assert_eq!((b.at(150).cnt(), b.read(reg::CR1)), (9, OPM | DIR));
}

/// RM0490 rev 6 section 17.3.20 and figure 107: a rising edge of TI2 starts the
/// counter, and in PWM mode 2 OC1 is high from CNT = CCR1 until the counter
/// rolls over. tDELAY is CCR1, and tPULSE is ARR - CCR1 and one tick, as the
/// counter is at ARR for one. Each trigger gives one pulse.
#[test]
fn a_trigger_gives_one_pulse_after_a_delay() {
    let mut b = on_trigger(sms::TRIGGER, 9, 0);
    b.drive(2, Drive::High, 100).drive(2, Drive::Low, 105).drive(2, Drive::High, 200);
    b.at(300);
    let pulses = [(103, Level::High), (110, Level::Low), (203, Level::High), (210, Level::Low)];
    assert_eq!(b.history(1)[1..], pulses);
}

/// RM0490 rev 6 section 17.3.20: with OCxFE "OCxRef (and OCx) are forced in
/// response to the stimulus, without taking in account the comparison. Its new
/// level is the same as if a compare match had occurred". The flag stays with
/// the match.
#[test]
fn a_fast_output_starts_the_pulse_with_the_trigger() {
    let mut b = on_trigger(sms::TRIGGER, 9, OC1FE);
    b.drive(2, Drive::High, 100).at(102);
    assert_eq!(b.sr() & CC1IF, 0);
    b.at(300);
    assert_eq!(b.history(1)[1..], [(100, Level::High), (110, Level::Low)]);
}

/// RM0490 rev 6 section 17.4.8: "OCFE acts only if the channel is configured in
/// PWM1 or PWM2 mode".
#[test]
fn a_fast_output_does_nothing_in_an_output_compare_mode() {
    let mut b = on_trigger(sms::TRIGGER, 9, 0);
    b.set(reg::CCMR1, ocm(1, mode::ACTIVE_ON_MATCH) | OC1FE | ccmr_bit(2, 0b01));
    b.drive(2, Drive::High, 100).at(300);
    assert_eq!(b.history(1).last(), Some(&(103, Level::High)));
}

/// RM0490 rev 6 section 17.4.8 has OCxFE for "an active edge on the trigger
/// input", which gated, external clock and encoder mode do not start by.
#[test]
fn a_fast_output_is_a_fault_in_the_slave_modes_without_a_start() {
    for sms in [sms::GATED, sms::EXTERNAL_CLOCK] {
        let mut b = on_trigger(sms::TRIGGER, 9, OC1FE);
        assert_eq!(
            b.write(reg::SMCR, smcr(sms, ts::TI2FP2)),
            refused("a timer's fast output (OCxFE) in gated, external clock or encoder mode")
        );
    }
}

/// RM0490 rev 6 section 18.4.3: in combined reset and trigger mode a trigger
/// "reinitializes the counter, generates an update of the registers and starts
/// the counter", also a counter that runs, whose pulse it starts over.
#[test]
fn a_trigger_in_the_combined_mode_restarts_a_one_pulse_counter() {
    let mut b = on_trigger(sms::RESET_TRIGGER, 9, 0);
    b.drive(2, Drive::High, 100).drive(2, Drive::Low, 102).drive(2, Drive::High, 105);
    assert_eq!((b.at(105).cnt(), b.read(reg::CR1)), (0, OPM | CEN));
    assert_eq!((b.at(114).cnt(), b.at(115).cnt()), (9, 0));
    assert_eq!(b.read(reg::CR1), OPM);
    let pulses = [(103, Level::High), (105, Level::Low), (108, Level::High), (115, Level::Low)];
    assert_eq!(b.history(1)[1..], pulses);
}

/// ES0568 rev 4 section 2.6.1: with OPM, SMS = 1000 and MSM, "If the trigger
/// arrives when the counter value is equal to the period value set in the
/// TIMx_ARR register, the one-pulse mode of the master timer does not work and
/// no pulse is generated on the output". With MSM clear "the problem is not
/// present".
#[test]
fn a_trigger_at_the_end_of_a_pulse_with_msm_is_a_finding() {
    for (msm, at, lost) in [(MSM, 109, true), (MSM, 108, false), (0, 109, false)] {
        let mut b = on_trigger(sms::RESET_TRIGGER, 9, 0);
        b.set(reg::SMCR, smcr(sms::RESET_TRIGGER, ts::TI2FP2) | msm);
        b.drive(2, Drive::High, 100).drive(2, Drive::Low, 104).drive(2, Drive::High, at);
        let time = b.mcu.time_of_cycle(120);
        let result = b.mcu.run_to(time);
        let found = matches!(
            result,
            Err(Fault::Component {
                fault: ComponentFault::Finding { kind: FindingKind::Erratum, .. },
                ..
            })
        );
        assert_eq!(found, lost, "MSM {msm:#x}, a trigger at cycle {at}: {result:?}");
    }
}
