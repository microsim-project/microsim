//! Tests of the slave mode controller, RM0490 rev 6 sections 18.3.15, 18.3.18,
//! 18.3.19 and 18.4.3, on TIM3 of the STM32C031, with its other timers as
//! masters.
//!
//! The bench is that of `tim3_tests.rs`: a counter enabled at cycle 100 with
//! PSC = 0 steps at 101, 102 and so on.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Level};
use microsim_core::{ComponentFault, FindingKind};

use super::slave::{sms, ts};
use super::tim3_tests::{Bench, bench, history, refused};
use super::*;
use crate::testing::in_u1;

const TIM1: u32 = 0x4001_2C00;
const TIM14: u32 = 0x4000_2000;
/// CC1S or CC2S = 01, the channel's own input, for channels 1 and 2.
const INPUTS: u32 = 0b01 | 0b01 << 8;

/// TIMx_SMCR with the slave mode `sms` and the trigger `ts`.
pub(super) fn smcr(sms: u32, ts: u32) -> u32 {
    sms & SMS | (sms >> 3) << 16 | (ts & 0b111) << 4
}

/// TIM3 in slave mode `sms` with the trigger `ts` and TIMx_CCER at `ccer`, and
/// TI1 and TI2 low from cycle 40 on.
fn slave(sms: u32, ts: u32, ccer: u32) -> Bench {
    let mut b = bench();
    b.drive(1, Drive::Low, 40).drive(2, Drive::Low, 40).at(50);
    b.set(reg::CCMR1, INPUTS).set(reg::CCER, ccer).set(reg::SMCR, smcr(sms, ts));
    b
}

/// Clock TIM1 and TIM14.
fn with_masters(mut b: Bench) -> Bench {
    b.mcu.write(0x4002_1040, Size::Word, 1 << 11 | 1 << 15).unwrap(); // RCC_APBENR2
    b
}

fn write(b: &mut Bench, addr: u32, value: u32) {
    b.mcu.write(addr, Size::Word, value).unwrap();
}

/// RM0490 rev 6 section 18.3.18, figure 156: "When TI1 rises, the counter is
/// cleared and restarts from 0. In the meantime, the trigger flag is set (TIF
/// bit in the TIMx_SR register)". The falling edge does nothing.
#[test]
fn in_reset_mode_a_rising_edge_restarts_the_counter() {
    let mut b = slave(sms::RESET, ts::TI1FP1, 0);
    b.at(100).set(reg::CR1, CEN);
    b.drive(1, Drive::High, 150).drive(1, Drive::Low, 160);
    assert_eq!((b.at(149).cnt(), b.sr() & (TIF | UIF)), (49, 0));
    assert_eq!((b.at(150).cnt(), b.sr() & (TIF | UIF)), (0, TIF | UIF));
    assert_eq!(b.at(170).cnt(), 20);
}

/// RM0490 rev 6 section 18.3.18: "The counter and its prescaler can be
/// reinitialized", and "all the preloaded registers (TIMx_ARR, TIMx_CCRx) are
/// updated".
#[test]
fn in_reset_mode_the_edge_clears_the_prescaler_and_loads_the_preloads() {
    let mut b = slave(sms::RESET, ts::TI1FP1, 0);
    b.set(reg::PSC, 9).set(reg::EGR, UG).set(reg::ARR, 500);
    b.at(100).set(reg::CR1, CEN | ARPE).set(reg::ARR, 2);
    b.drive(1, Drive::High, 155);
    assert_eq!(b.at(154).cnt(), 5);
    assert_eq!((b.at(164).cnt(), b.at(165).cnt()), (0, 1), "a whole period from the edge on");
    assert_eq!(b.at(185).cnt(), 0, "the counter overflows at the new ARR");
}

/// RM0490 rev 6 section 18.4.1: with URS set "Only counter
/// overflow/underflow generates an update interrupt", so not "Update
/// generation through the slave mode controller". The section's UDIS lets the
/// counter and the prescaler be "reinitialized if the UG bit is set or if a
/// hardware reset is received from the slave mode controller".
#[test]
fn a_reset_by_the_trigger_follows_urs_and_udis() {
    for cr1 in [URS, UDIS] {
        let mut b = slave(sms::RESET, ts::TI1FP1, 0);
        b.at(100).set(reg::CR1, CEN | cr1).drive(1, Drive::High, 150);
        assert_eq!((b.at(155).cnt(), b.sr() & (TIF | UIF)), (5, TIF), "{cr1:#X}");
    }
}

/// RM0490 rev 6 section 18.4.11: CCxP makes TIxFP1 "inverted/falling edge",
/// and with CCxNP "non-inverted/both edges", in "reset, external clock or
/// trigger mode". Section 18.4.3: "TI1F_ED outputs 1 pulse for each transition
/// on TI1F".
#[test]
fn the_polarity_and_the_edge_detector_choose_the_edges() {
    for (trigger, ccer, at_160, at_180) in [
        (ts::TI1FP1, 0, 10, 30),
        (ts::TI1FP1, CC1P, 60, 10),
        (ts::TI1FP1, CC1P | CC1NP, 10, 10),
        (ts::TI1F_ED, 0, 10, 10),
        (ts::TI1F_ED, CC1P, 10, 10),
    ] {
        let mut b = slave(sms::RESET, trigger, ccer);
        b.at(100).set(reg::CR1, CEN);
        b.drive(1, Drive::High, 150).drive(1, Drive::Low, 170);
        let counts = (b.at(160).cnt(), b.at(180).cnt());
        assert_eq!(counts, (at_160, at_180), "TS {trigger:#b}, CCER {ccer:#b}");
    }
}

/// RM0490 rev 6 section 18.3.18, figure 157: "The counter starts counting on
/// the internal clock as long as TI1 is low and stops as soon as TI1 becomes
/// high. The TIF flag in the TIMx_SR register is set both when the counter
/// starts or stops."
#[test]
fn in_gated_mode_the_counter_counts_while_the_trigger_is_active() {
    let mut b = slave(sms::GATED, ts::TI1FP1, CC1P);
    b.at(100).set(reg::CR1, CEN);
    b.drive(1, Drive::High, 150).drive(1, Drive::Low, 170);
    assert_eq!((b.at(149).cnt(), b.sr() & TIF), (49, 0));
    assert_eq!((b.at(150).cnt(), b.sr() & TIF), (50, TIF));
    b.set(reg::SR, !TIF);
    assert_eq!((b.at(169).cnt(), b.sr() & TIF), (50, 0));
    assert_eq!((b.at(180).cnt(), b.sr() & TIF), (60, TIF));
    assert_eq!(b.read(reg::CR1) & CEN, CEN, "CEN stays set");
}

/// RM0490 rev 6 section 18.3.18: "in gated mode, the counter doesn't start if
/// CEN=0, whatever is the trigger input level". The prescaler holds its count
/// while the gate is closed.
#[test]
fn in_gated_mode_cen_and_the_trigger_both_enable_the_counter() {
    let mut b = slave(sms::GATED, ts::TI1FP1, 0);
    b.set(reg::PSC, 9).set(reg::EGR, UG).set(reg::SR, 0);
    b.drive(1, Drive::High, 100);
    assert_eq!((b.at(150).cnt(), b.sr() & TIF), (0, 0));
    b.at(200).set(reg::CR1, CEN).drive(1, Drive::Low, 215).drive(1, Drive::High, 300);
    assert_eq!(b.at(290).cnt(), 1);
    assert_eq!((b.at(304).cnt(), b.at(305).cnt()), (1, 2), "5 cycles before the gate, 5 after");
}

/// RM0490 rev 6 section 18.3.18, figure 158: "When a rising edge occurs on
/// TI2, the counter starts counting on the internal clock and the TIF flag is
/// set." Section 18.4.3: "The counter starts at a rising edge of the trigger
/// TRGI (but it is not reset)."
#[test]
fn in_trigger_mode_a_rising_edge_starts_the_counter() {
    let mut b = slave(sms::TRIGGER, ts::TI2FP2, 0);
    b.set(reg::CNT, 34);
    b.drive(2, Drive::High, 150).drive(2, Drive::Low, 155).drive(2, Drive::High, 160);
    assert_eq!((b.at(149).cnt(), b.read(reg::CR1) & CEN, b.sr() & TIF), (34, 0, 0));
    assert_eq!((b.at(150).cnt(), b.read(reg::CR1) & CEN, b.sr() & TIF), (34, CEN, TIF));
    assert_eq!(b.at(151).cnt(), 35);
    assert_eq!(b.at(165).cnt(), 49, "the next edge changes nothing");
    b.set(reg::CR1, 0);
    assert_eq!(b.at(180).cnt(), 49, "firmware stops it");
}

/// RM0490 rev 6 section 18.4.3: in the combined mode a rising edge of TRGI
/// "reinitializes the counter, generates an update of the registers and starts
/// the counter".
#[test]
fn in_reset_and_trigger_mode_a_rising_edge_restarts_and_starts_the_counter() {
    let mut b = slave(sms::RESET_TRIGGER, ts::TI1FP1, 0);
    b.set(reg::CNT, 34).drive(1, Drive::High, 150);
    assert_eq!(b.at(149).cnt(), 34);
    assert_eq!((b.at(150).cnt(), b.sr() & (TIF | UIF)), (0, TIF | UIF));
    assert_eq!(b.at(160).cnt(), 10);
}

/// RM0490 rev 6 section 18.3.3, figure 134: in external clock mode 1 "The
/// counter can count at each rising or falling edge on a selected input", and
/// "When a rising edge occurs on TI2, the counter counts once and the TIF flag
/// is set."
#[test]
fn in_external_clock_mode_1_the_counter_counts_the_edges() {
    let mut b = slave(sms::EXTERNAL_CLOCK, ts::TI2FP2, 0);
    b.set(reg::ARR, 2);
    b.drive(2, Drive::High, 60).drive(2, Drive::Low, 65);
    b.at(100).set(reg::CR1, CEN).set(reg::SR, 0);
    for (edge, counted) in [(110, 1), (120, 2), (130, 0), (140, 1)] {
        b.drive(2, Drive::High, edge).drive(2, Drive::Low, edge + 5);
        b.at(edge - 1).set(reg::SR, 0);
        let expected = if counted == 0 { TIF | UIF } else { TIF };
        assert_eq!((b.at(edge).cnt(), b.sr() & (TIF | UIF)), (counted, expected), "{edge}");
    }
}

/// RM0490 rev 6 section 18.3.3, figure 133: the edges are CK_PSC, which the
/// prescaler divides.
#[test]
fn the_prescaler_divides_the_external_clock() {
    let mut b = slave(sms::EXTERNAL_CLOCK, ts::TI1FP1, 0);
    b.set(reg::PSC, 2).set(reg::EGR, UG).at(100).set(reg::CR1, CEN);
    for edge in 1..=7 {
        let cycle = 100 + 10 * edge;
        b.drive(1, Drive::High, cycle).drive(1, Drive::Low, cycle + 5);
        assert_eq!(u64::from(b.at(cycle).cnt()), edge / 3, "after {edge} edges");
    }
}

/// RM0490 rev 6 section 18.4.3: with SMS = 000 "the prescaler is clocked
/// directly by the internal clock" if CEN is set.
#[test]
fn leaving_external_clock_mode_1_counts_the_internal_clock_again() {
    let mut b = slave(sms::EXTERNAL_CLOCK, ts::TI1FP1, 0);
    b.at(100).set(reg::CR1, CEN);
    assert_eq!(b.at(200).cnt(), 0);
    b.set(reg::SMCR, 0);
    assert_eq!(b.at(210).cnt(), 10);
    b.set(reg::SMCR, smcr(sms::EXTERNAL_CLOCK, ts::TI1FP1));
    assert_eq!(b.at(220).cnt(), 10);
}

/// RM0490 rev 6 section 18.3.6: in PWM input mode TIMx_CCR1 has the period and
/// TIMx_CCR2 the high time of the signal on TI1, which resets the counter.
#[test]
fn pwm_input_mode_measures_the_period_and_the_duty() {
    let mut b = bench();
    b.drive(1, Drive::Low, 40).at(50);
    b.set(reg::CCMR1, 0b01 | 0b10 << 8).set(reg::CCER, cce(1) | cce(2) | ccp(2));
    b.set(reg::SMCR, smcr(sms::RESET, ts::TI1FP1)).at(100).set(reg::CR1, CEN);
    for rise in [130, 170, 210] {
        b.drive(1, Drive::High, rise).drive(1, Drive::Low, rise + 15);
    }
    b.at(220);
    assert_eq!((b.ccr(1), b.ccr(2)), (40, 15));
}

/// RM0490 rev 6 section 18.3.19, "Using one timer as prescaler for another
/// timer": the update events of the master clock the slave through its TRGO.
/// Table 85: TIM1 is TIM3's ITR0.
#[test]
fn a_timer_counts_the_update_events_of_another() {
    let mut b = with_masters(bench());
    write(&mut b, TIM1 + reg::ARR, 9);
    write(&mut b, TIM1 + reg::CR2, mms::UPDATE << 4);
    b.set(reg::SMCR, smcr(sms::EXTERNAL_CLOCK, 0)).set(reg::CR1, CEN);
    b.at(100);
    write(&mut b, TIM1 + reg::CR1, CEN);
    assert_eq!((b.at(109).cnt(), b.at(110).cnt()), (0, 1));
    assert_eq!((b.at(199).cnt(), b.at(200).cnt()), (9, 10));
}

/// RM0490 rev 6 section 18.3.19, figure 162, "Using one timer to enable
/// another timer": the slave in gated mode counts only while OC1REF of the
/// master is high.
#[test]
fn oc1ref_of_a_timer_gates_another() {
    let mut b = with_masters(bench());
    write(&mut b, TIM1 + reg::ARR, 99);
    write(&mut b, TIM1 + reg::CCR1, 30);
    write(&mut b, TIM1 + reg::CCMR1, ocm(1, mode::PWM1));
    write(&mut b, TIM1 + reg::CR2, mms::OC1REF << 4);
    b.at(90).set(reg::SMCR, smcr(sms::GATED, 0));
    b.at(100).set(reg::CR1, CEN);
    write(&mut b, TIM1 + reg::CR1, CEN);
    assert_eq!((b.at(130).cnt(), b.at(199).cnt()), (30, 30));
    assert_eq!((b.at(230).cnt(), b.at(299).cnt()), (60, 60));
}

/// RM0490 rev 6 section 18.3.19, "Starting 2 timers synchronously": CEN of the
/// master starts the slave in trigger mode, each stepping at the same cycles.
#[test]
fn cen_of_a_timer_starts_another() {
    let mut b = with_masters(bench());
    write(&mut b, TIM1 + reg::CR2, mms::ENABLE << 4);
    b.set(reg::SMCR, smcr(sms::TRIGGER, 0)).at(100);
    write(&mut b, TIM1 + reg::CR1, CEN);
    let master = |b: &mut Bench| b.mcu.read(TIM1 + reg::CNT, Size::Word).unwrap();
    b.at(150);
    assert_eq!((master(&mut b), b.cnt()), (50, 50));
}

/// RM0490 rev 6 section 18.3.19, figure 161, and table 85: OC1 of TIM14, which
/// has no TRGO, is TIM3's ITR3. While the output is off, the trigger is low.
#[test]
fn oc1_of_a_timer_without_trgo_is_a_trigger() {
    let mut b = with_masters(bench());
    write(&mut b, TIM14 + reg::ARR, 99);
    write(&mut b, TIM14 + reg::CCR1, 20);
    write(&mut b, TIM14 + reg::CCMR1, ocm(1, mode::PWM2));
    b.set(reg::SMCR, smcr(sms::TRIGGER, 3)).at(80);
    write(&mut b, TIM14 + reg::CCER, CC1E);
    b.at(100);
    write(&mut b, TIM14 + reg::CR1, CEN);
    assert_eq!((b.at(120).cnt(), b.at(130).cnt()), (0, 10));
}

/// RM0490 rev 6 section 18.4.2: MMS = 000 is for UG or a "reset [...]
/// generated by the trigger input (slave mode controller configured in reset
/// mode)", and with MMS = 001 "The Counter Enable signal is generated by a
/// logic AND between the CEN control bit and the trigger input when configured
/// in gated mode".
#[test]
fn the_trigger_output_follows_the_slave_mode_controller() {
    for (mode, trgo, expected) in [
        (sms::RESET, mms::RESET, [(150, Level::High), (151, Level::Low)]),
        (sms::GATED, mms::ENABLE, [(150, Level::High), (170, Level::Low)]),
        (sms::TRIGGER, mms::ENABLE, [(150, Level::High), (200, Level::Low)]),
    ] {
        let mut b = slave(mode, ts::TI1FP1, 0);
        b.set(reg::CR2, trgo << 4).at(100);
        if mode != sms::TRIGGER {
            b.set(reg::CR1, CEN);
        }
        b.drive(1, Drive::High, 150).drive(1, Drive::Low, 170).at(200).set(reg::CR1, 0).at(201);
        let net = b.mcu.nets().find("TIM3_TRGO").unwrap();
        let changes = history(&b.mcu, net);
        assert_eq!(changes[changes.len() - 2..], expected, "SMS {mode:#b}");
    }
}

/// RM0490 rev 6 section 18.4.4: TIE enables the trigger interrupt, which wakes
/// the core at the edge.
#[test]
fn the_trigger_requests_its_interrupt() {
    let mut b = slave(sms::RESET, ts::TI1FP1, 0);
    b.set(reg::DIER, TIE).drive(1, Drive::High, 150);
    assert!(!b.at(150).requested(150));
    assert!(b.requested(151));
}

/// A trigger input that floats is a finding: on hardware, it could trigger at
/// any time.
#[test]
fn a_floating_trigger_input_is_a_finding() {
    let mut b = bench();
    b.set(reg::CCMR1, INPUTS);
    let finding = ComponentFault::Finding {
        kind: FindingKind::FloatingInput,
        net: Some("TIM3_CH1_IN".into()),
        time: b.mcu.time_of_cycle(b.mcu.cycles()),
        by: "a timer's trigger input",
    };
    assert_eq!(b.write(reg::SMCR, smcr(sms::RESET, ts::TI1FP1)), Err(in_u1(finding)));
}

/// RM0490 rev 6 table 85 has no ITR1 and ITR2 on the STM32C031. Section 18.4.3
/// reserves SMS from 1001 and TS from 01000 on, rules TI1F_ED out in gated
/// mode, and has TS "changed only when they are not used (e.g. when SMS=000)".
#[test]
fn settings_that_cannot_work_are_refused() {
    let mut b = bench();
    b.at(50).set(reg::CCMR1, INPUTS);
    let missing = "an internal trigger that the timer does not have (TIMx_SMCR TS)";
    let own = smcr(sms::RESET, ts::TI1FP1);
    for (value, what) in [
        (smcr(sms::RESET, 1), missing),
        (smcr(sms::RESET, 2), missing),
        (smcr(0b1001, 0), "a reserved TIMx_SMCR SMS value"),
        (smcr(sms::RESET, 0) | 1 << 20, "a reserved TIMx_SMCR TS value"),
        (
            smcr(sms::GATED, ts::TI1F_ED),
            "timer gated mode with TI1F_ED as the trigger (TIMx_SMCR SMS, TS)",
        ),
    ] {
        assert_eq!(b.write(reg::SMCR, value), refused(what), "{value:#X}");
        assert_eq!(b.read(reg::SMCR), 0);
    }
    b.drive(1, Drive::Low, 60).drive(2, Drive::Low, 60).at(70);
    b.set(reg::SMCR, own).set(reg::SMCR, own | MSM);
    assert_eq!(b.read(reg::SMCR), own | MSM);
    let changed = refused("changing TIMx_SMCR TS while the timer uses the trigger");
    assert_eq!(b.write(reg::SMCR, smcr(sms::RESET, ts::TI2FP2)), changed);
    assert_eq!(b.write(reg::SMCR, 0), Ok(()));
}

/// The input of the trigger has the settings of its channel, which a write of
/// any register can take from under the slave mode controller.
#[test]
fn settings_that_the_trigger_input_cannot_work_with_are_refused() {
    let output = "a timer's trigger from the input of a channel set up as an output (TIMx_CCMR1)";
    let mut b = bench();
    b.at(50).set(reg::CCMR1, ocm(1, mode::PWM1));
    assert_eq!(b.write(reg::SMCR, smcr(sms::RESET, ts::TI1FP1)), refused(output));

    let mut b = slave(sms::GATED, ts::TI1FP1, 0);
    assert_eq!(b.write(reg::CCMR1, ocm(1, mode::PWM1)), refused(output));
    assert_eq!(b.write(reg::CCMR1, ocm(2, mode::PWM1)), Ok(()), "channel 2 is free");
    b.set(reg::CCMR1, INPUTS);
    assert_eq!(
        b.write(reg::CCER, CC1P | CC1NP),
        refused("timer gated mode with both edges of its trigger (CCxNP)")
    );
    // Section 18.4.11: "CC1NP=1, CC1P=0: This configuration is reserved".
    b.set(reg::CCMR1, 0);
    assert_eq!(
        b.write(reg::CCER, CC1NP),
        refused("TIMx_CCER CCxNP, which only input capture uses")
    );
}

/// TIM3 in encoder mode 3 with TIMx_CCER at `ccer`, counting from 10 up to 99
/// from cycle 100 on, with TI1 and TI2 low.
fn encoder(ccer: u32) -> Bench {
    let mut b = slave(sms::ENCODER_3, 0, ccer);
    b.set(reg::ARR, 99).set(reg::CNT, 10).at(100).set(reg::CR1, CEN);
    b
}

/// RM0490 rev 6 section 18.3.15, table 84: each edge of TI1 and TI2 counts, up
/// while TI1 leads and down while TI2 does. DIR follows.
#[test]
fn an_encoder_counts_up_or_down_as_table_84_has_it() {
    let mut b = encoder(0);
    let mut cycle = 110;
    let (high, low) = (Drive::High, Drive::Low);
    for (input, drive, counter) in [
        (1, high, (11, false)), // TI1 rises with TI2 low: up
        (2, high, (12, false)), // TI2 rises with TI1 high: up
        (1, low, (13, false)),  // TI1 falls with TI2 high: up
        (2, low, (14, false)),  // TI2 falls with TI1 low: up
        (2, high, (13, true)),  // TI2 rises with TI1 low: down
        (1, high, (12, true)),  // TI1 rises with TI2 high: down
        (2, low, (11, true)),   // TI2 falls with TI1 high: down
        (1, low, (10, true)),   // TI1 falls with TI2 low: down
    ] {
        b.drive(input, drive, cycle).at(cycle + 5);
        assert_eq!(b.counter(), counter, "TI{input} goes {drive:?}");
        cycle += 10;
    }
    assert_eq!(b.at(300).cnt(), 10, "nothing else clocks it");
}

/// RM0490 rev 6 figure 155: with "TI1FP1 polarity inverted", the counter counts
/// the other way. Figure 154: jitter on one input counts to and fro.
#[test]
fn the_polarity_turns_an_encoder_round_and_jitter_cancels_out() {
    let mut b = encoder(CC1P);
    b.drive(1, Drive::High, 110);
    assert_eq!(b.at(115).counter(), (9, true));
    b.drive(1, Drive::Low, 120);
    assert_eq!(b.at(125).counter(), (10, false));
    b.drive(1, Drive::High, 130);
    assert_eq!(b.at(135).counter(), (9, true));
}

/// RM0490 rev 6 section 18.3.15: the counter counts "0 to ARR or ARR down to 0
/// depending on the direction", and "the capture, compare, prescaler, trigger
/// output features continue to work as normal".
#[test]
fn an_encoder_wraps_at_0_and_arr_and_uses_the_prescaler() {
    let mut b = encoder(0);
    b.set(reg::CNT, 0).set(reg::SR, 0).drive(2, Drive::High, 110);
    assert_eq!((b.at(115).counter(), b.uif()), ((99, true), UIF));
    b.set(reg::SR, 0).drive(2, Drive::Low, 120);
    assert_eq!((b.at(125).counter(), b.uif()), ((0, false), UIF));

    let mut b = encoder(0);
    b.set(reg::PSC, 1).set(reg::EGR, UG);
    b.drive(1, Drive::High, 110).drive(2, Drive::High, 120).drive(1, Drive::Low, 130);
    assert_eq!((b.at(115).cnt(), b.at(125).cnt(), b.at(135).cnt()), (0, 1, 1));
}

/// RM0490 rev 6 section 18.4.1: DIR "is read only when the timer is configured
/// in [...] Encoder mode". Section 18.3.15: "assuming that it is enabled (CEN
/// bit in TIMx_CR1 register written to '1')".
#[test]
fn an_encoder_needs_cen_and_owns_dir() {
    let mut b = encoder(0);
    b.set(reg::CR1, CEN | DIR);
    assert_eq!(b.counter(), (10, false));
    b.set(reg::CR1, 0).drive(2, Drive::High, 110);
    assert_eq!(b.at(115).counter(), (10, true), "stopped, but the direction is seen");
}

/// RM0490 rev 6 table 84 has the directions "assuming TI1 and TI2 do not switch
/// at the same time".
#[test]
fn both_inputs_of_an_encoder_changing_at_once_is_a_finding() {
    let mut b = encoder(0);
    b.drive(1, Drive::High, 110).drive(2, Drive::High, 110);
    let time = b.mcu.time_of_cycle(115);
    let fault = b.mcu.advance_to(time).unwrap_err().to_string();
    assert!(fault.contains("TI1 and TI2 of a timer in encoder mode"), "{fault}");
}

/// RM0490 rev 6 section 18.3.15: "CC1NP and CC2NP must be kept cleared", and an
/// encoder does not count centre-aligned.
#[test]
fn settings_that_an_encoder_cannot_work_with_are_refused() {
    let mut b = encoder(0);
    let negated = refused("timer encoder mode with TIMx_CCER CC1NP or CC2NP set");
    assert_eq!(b.write(reg::CCER, CC1P | CC1NP), negated);
    b.set(reg::CR1, 0);
    let centre = refused("timer encoder mode with centre-aligned counting (TIMx_CR1 CMS)");
    assert_eq!(b.write(reg::CR1, 0b01 << 5), centre);
}

/// RM0490 rev 6 section 18.4.5: TIF is set by an active edge on TRGI "when the
/// slave mode controller is enabled in all modes but gated mode".
#[test]
fn an_encoder_sets_tif_at_the_edges_of_its_trigger() {
    let mut b = encoder(0);
    b.set(reg::SMCR, 0).set(reg::SMCR, smcr(sms::ENCODER_3, ts::TI1FP1)).set(reg::SR, 0);
    b.drive(2, Drive::High, 110).drive(1, Drive::High, 120);
    assert_eq!((b.at(115).sr() & TIF, b.at(125).sr() & TIF), (0, TIF));
}

/// TIM3 with ETR on PA2 (AF3), low from cycle 40 on, and TI1 and TI2 low too,
/// with TIMx_SMCR at `smcr`. It starts at cycle 100 if `start`.
pub(super) fn external(smcr: u32, start: bool) -> (Bench, DriverId) {
    let mut b = bench();
    write(&mut b, 0x5000_0020, 3 << 8 | 1 << 24 | 1 << 28); // GPIOA_AFRL: PA2, PA6, PA7
    let moder = b.mcu.read(0x5000_0000, Size::Word).unwrap();
    write(&mut b, 0x5000_0000, moder & !(0b11 << 4) | 0b10 << 4);
    let etr = b.mcu.pad("PA2").unwrap();
    let outside = b.mcu.sim.component_add("outside", None);
    b.mcu.sim.rails_set(outside, b.mcu.rails);
    let etr = b.mcu.nets_mut().driver_add(etr, outside, Electrical::PLACEHOLDER);
    drive(&mut b, etr, Drive::Low, 40);
    b.drive(1, Drive::Low, 40).drive(2, Drive::Low, 40).at(50);
    b.set(reg::CCMR1, INPUTS).set(reg::SMCR, smcr).at(100);
    if start {
        b.set(reg::CR1, CEN);
    }
    (b, etr)
}

/// Drive ETR at the edge of `cycle`.
pub(super) fn drive(b: &mut Bench, etr: DriverId, drive: Drive, cycle: u64) {
    let time = b.mcu.time_of_cycle(cycle);
    b.mcu.driver_schedule(etr, drive, time);
}

/// `count` pulses on ETR from `cycle` on, each high for the first half of
/// `period` cycles.
fn pulses(b: &mut Bench, etr: DriverId, cycle: u64, period: u64, count: u64) {
    for rise in (0..count).map(|n| cycle + n * period) {
        drive(b, etr, Drive::High, rise);
        drive(b, etr, Drive::Low, rise + period / 2);
    }
}

/// RM0490 rev 6 section 18.3.3, "External clock source mode 2": with ECE, "The
/// counter can count at each rising or falling edge on the external trigger
/// input ETR". Section 18.4.3: with ETP set, ETR is "active at low level or
/// falling edge".
#[test]
fn in_external_clock_mode_2_the_counter_counts_the_edges_of_etr() {
    for (etp, first) in [(0, 110), (ETP, 115)] {
        let (mut b, etr) = external(ECE | etp, true);
        pulses(&mut b, etr, 110, 10, 20);
        assert_eq!((b.at(first - 1).cnt(), b.at(first).cnt()), (0, 1), "ETP {etp:#X}");
        assert_eq!(b.at(400).cnt(), 20);
        assert_eq!(b.sr() & TIF, 0, "no trigger");
    }
}

/// RM0490 rev 6 section 18.4.3: ETPS divides ETRP's frequency by 1, 2, 4 or 8.
#[test]
fn etps_divides_etr() {
    for (etps, count) in [(0, 16), (1, 8), (2, 4), (3, 2)] {
        let (mut b, etr) = external(ECE | etps << 12, true);
        pulses(&mut b, etr, 110, 10, 16);
        assert_eq!(b.at(300).cnt(), count, "ETPS {etps:#b}");
    }
}

/// RM0490 rev 6 section 18.4.3: "External trigger signal ETRP frequency must be
/// at most 1/4 of CK_INT frequency. A prescaler can be enabled to reduce ETRP
/// frequency."
#[test]
fn etr_faster_than_a_quarter_of_the_timer_clock_is_a_finding() {
    let until = |b: &mut Bench| {
        let time = b.mcu.time_of_cycle(200);
        b.mcu.advance_to(time).map(|_| ())
    };
    let (mut b, etr) = external(ECE, true);
    pulses(&mut b, etr, 110, 4, 5);
    assert_eq!((until(&mut b), b.cnt()), (Ok(()), 5));

    let (mut b, etr) = external(ECE, true);
    pulses(&mut b, etr, 110, 2, 5);
    let finding = ComponentFault::Finding {
        kind: FindingKind::ClockFrequency,
        net: Some("TIM3_ETR".into()),
        time: b.mcu.time_of_cycle(112),
        by: "a timer's external trigger input ETR",
    };
    assert_eq!(until(&mut b), Err(in_u1(finding)));

    let (mut b, etr) = external(ECE | 1 << 12, true);
    pulses(&mut b, etr, 110, 2, 4);
    assert_eq!((until(&mut b), b.cnt()), (Ok(()), 2));
}

/// RM0490 rev 6 section 18.3.18, figure 159: "A rising edge on TI1 enables the
/// counter and sets the TIF flag. The counter then counts on ETR rising edges."
#[test]
fn external_clock_mode_2_works_beside_trigger_mode() {
    let (mut b, etr) = external(ECE | smcr(sms::TRIGGER, ts::TI1FP1), false);
    b.set(reg::CNT, 34).drive(1, Drive::High, 145);
    pulses(&mut b, etr, 110, 20, 5);
    assert_eq!((b.at(140).cnt(), b.sr() & TIF), (34, 0));
    assert_eq!((b.at(149).cnt(), b.sr() & TIF), (34, TIF));
    assert_eq!((b.at(150).cnt(), b.at(170).cnt(), b.at(190).cnt()), (35, 36, 37));
}

/// RM0490 rev 6 section 18.4.3: TS = 00111 selects ETRF as TRGI, for any slave
/// mode.
#[test]
fn etr_triggers_the_slave_modes() {
    for (mode, etps, expected) in [
        (sms::RESET, 0, [0, 40]),
        (sms::RESET, 1, [50, 90]),
        (sms::GATED, 0, [0, 20]),
        (sms::EXTERNAL_CLOCK, 0, [1, 1]),
    ] {
        let (mut b, etr) = external(smcr(mode, ts::ETRF) | etps << 12, true);
        pulses(&mut b, etr, 150, 40, 1);
        assert_eq!([b.at(150).cnt(), b.at(190).cnt()], expected, "{mode:#b}, ETPS {etps}");
    }
}

/// RM0490 rev 6 section 18.4.3: with ECE, "TRGI must not be connected to ETRF",
/// and the modes beside it are "reset mode, gated mode and trigger mode". The
/// divider has no level to gate by.
#[test]
fn settings_that_etr_cannot_work_with_are_refused() {
    let both = "timer external clock mode 2 with another external clock or ETRF as the trigger";
    let gated = "timer gated mode with a prescaled ETR (TIMx_SMCR ETPS)";
    for (value, what) in [
        (ECE | smcr(sms::RESET, ts::ETRF), both),
        (ECE | smcr(sms::EXTERNAL_CLOCK, ts::TI1FP1), both),
        (ECE | smcr(sms::ENCODER_3, 0), both),
        (smcr(sms::GATED, ts::ETRF) | 1 << 12, gated),
    ] {
        let (mut b, _) = external(0, false);
        assert_eq!(b.write(reg::SMCR, value), refused(what), "{value:#X}");
    }
    let what = "the timer's ETR with its prescaler and a filter or CKD (TIMx_SMCR ETPS, ETF)";
    let (mut b, _) = external(ECE | 1 << 12, false);
    assert_eq!(b.write(reg::CR1, 1 << 8), refused(what));
    assert_eq!(b.write(reg::SMCR, ECE | 1 << 12 | 1 << 8), refused(what));
}

/// TIM3 with channel 3, on PB0, in `mode` with OCxCE as `clear`, CCR3 at
/// `ccr` and ARR = 19, and ETRF clearing OCxREF. It starts at cycle 100, so
/// that the counter is 0 at cycles 120, 140 and so on.
fn clearing(mode: u32, clear: u32, ccr: u32) -> (Bench, DriverId) {
    let (mut b, etr) = external(OCCS, false);
    b.set(reg::ARR, 19).set(reg::CCR3, ccr).set(reg::CCMR2, ocm(3, mode) | clear);
    b.set(reg::CCER, cce(3)).set(reg::CR1, CEN);
    (b, etr)
}

/// The levels of channel 3's pin from cycle 101 on.
fn output(b: &Bench) -> Vec<(u64, Level)> {
    b.history(3).into_iter().filter(|&(cycle, _)| cycle > 100).collect()
}

const HIGH: Level = Level::High;
const LOW: Level = Level::Low;

/// RM0490 rev 6 section 18.3.12, figure 151: "The OCxREF signal for a given
/// channel can be reset by applying a high level on the ETRF input (OCxCE
/// enable bit set to 1 [...]). OCxREF remains low until the next transition to
/// the active state, on the following PWM cycle."
#[test]
fn a_high_etrf_clears_ocxref_until_the_next_pwm_cycle() {
    for (clear, expected) in [
        (0, vec![(110, LOW), (120, HIGH), (130, LOW), (140, HIGH), (150, LOW)]),
        (OC1CE, vec![(105, LOW), (120, HIGH), (130, LOW), (140, HIGH), (150, LOW)]),
    ] {
        let (mut b, etr) = clearing(mode::PWM1, clear, 10);
        drive(&mut b, etr, Drive::High, 105);
        drive(&mut b, etr, Drive::Low, 107);
        b.at(155);
        assert_eq!(output(&b), expected, "OCxCE {clear:#X}");
    }
}

/// RM0490 rev 6 figure 151, "ocref_clr_int still high": OCxREF that would turn
/// active while ETRF is high stays low for the whole cycle.
#[test]
fn an_etrf_that_is_still_high_clears_the_next_cycle_too() {
    let (mut b, etr) = clearing(mode::PWM1, OC1CE, 10);
    drive(&mut b, etr, Drive::High, 115);
    drive(&mut b, etr, Drive::Low, 125);
    b.at(155);
    assert_eq!(output(&b), [(110, LOW), (140, HIGH), (150, LOW)]);
}

/// RM0490 rev 6 section 18.3.12: "In case of a PWM with a 100% duty cycle (if
/// CCRx>ARR), OCxREF is enabled again at the next counter overflow."
#[test]
fn with_a_full_duty_ocxref_returns_at_the_overflow() {
    for (mode, ccr) in [(mode::PWM1, 20), (mode::PWM2, 0)] {
        let (mut b, etr) = clearing(mode, OC1CE, ccr);
        drive(&mut b, etr, Drive::High, 125);
        drive(&mut b, etr, Drive::Low, 127);
        b.at(170);
        assert_eq!(output(&b), [(125, LOW), (140, HIGH)], "OCxM {mode:#b}");
    }
}

/// RM0490 rev 6 section 18.3.12: OCREF clear "does not work in forced mode".
#[test]
fn etrf_does_not_clear_a_forced_output() {
    let (mut b, etr) = clearing(mode::FORCE_ACTIVE, OC1CE, 10);
    drive(&mut b, etr, Drive::High, 125);
    b.at(150);
    assert_eq!(output(&b), []);
}

/// ES0568 rev 4 section 2.6.3 and ES0418 rev 6 section 2.8.3: "The PWM output
/// remains inactive during one extra PWM cycle if [...] The output is cleared
/// by the ocref_clr event. The timer reset occurs before the programmed compare
/// event."
#[test]
fn a_reset_before_the_compare_event_keeps_the_output_cleared() {
    let (mut b, etr) = clearing(mode::PWM1, OC1CE, 10);
    b.set(reg::SMCR, OCCS | smcr(sms::RESET, ts::TI1FP1));
    drive(&mut b, etr, Drive::High, 103);
    drive(&mut b, etr, Drive::Low, 105);
    b.drive(1, Drive::High, 107).at(155);
    // The counter restarts at 107 and overflows at 127 and 147.
    assert_eq!(output(&b), [(103, LOW), (127, HIGH), (137, LOW), (147, HIGH)]);
}

/// RM0490 rev 6 section 18.4.3: with OCCS clear, "OCREF_CLR_INT is
/// unconnected".
#[test]
fn without_occs_ocref_clear_is_unconnected() {
    let (mut b, etr) = clearing(mode::PWM1, 0, 10);
    b.set(reg::SMCR, 0).set(reg::CCMR2, ocm(3, mode::PWM1) | OC1CE);
    drive(&mut b, etr, Drive::High, 105);
    b.at(125);
    assert_eq!(output(&b), [(110, LOW), (120, HIGH)]);
}

/// RM0490 rev 6 section 18.3.12: for OCREF clear, "The external trigger
/// prescaler should be kept off", and "The external clock mode 2 must be
/// disabled".
#[test]
fn ocref_clear_with_the_prescaler_or_the_external_clock_is_refused() {
    let what =
        "OCREF clear by ETR with its prescaler or external clock mode 2 (TIMx_SMCR ETPS, ECE)";
    for bits in [ECE, 1 << 12] {
        let (mut b, _) = clearing(mode::PWM1, OC1CE, 10);
        assert_eq!(b.write(reg::SMCR, OCCS | bits), refused(what), "{bits:#X}");
    }
}

/// RM0490 rev 6 sections 18.4.4 and 18.4.6: with TDE, "Trigger DMA request
/// enable", an edge of TRGI requests the DMA, on TIM3's own line of table 49.
#[test]
fn tde_has_a_trigger_request_the_dma() {
    for (dier, expected) in [(TDE, Level::High), (TIE, Level::Low)] {
        let mut b = slave(sms::RESET, ts::TI1FP1, 0);
        b.set(reg::DIER, dier).drive(1, Drive::High, 150).at(160);
        let request = b.mcu.nets().find("TIM3_TRGI_DMA").unwrap();
        assert_eq!(b.mcu.nets().level(request), expected, "DIER {dier:#x}");
    }
}
