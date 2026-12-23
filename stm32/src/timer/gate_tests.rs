//! Tests of what a timer does without its clock, once RCC_APBENR1 has stopped
//! it, on TIM3 of the STM32C031. RM0490 rev 6 section 5.3.1: "The HCLK and PCLK
//! to individual peripherals and memories can be stopped (clock gating) at any
//! time to reduce the power consumption".
//!
//! The bench is that of `tim3_tests.rs`: a counter enabled at cycle 100 with
//! PSC = 0 steps at 101, 102 and so on.

use microsim_core::sim::net::{Drive, Level};
use microsim_core::{ComponentFault, Fault, FindingKind};

use super::slave::{sms, ts};
use super::slave_tests::smcr;
use super::tim3_tests::{Bench, bench};
use super::*;
use crate::testing::in_u1;

const RCC_CFGR: u32 = 0x4002_1008;
const RCC_APBENR1: u32 = 0x4002_103C;
const TIM3EN: u32 = 1 << 1;

/// Stop or start TIM3's clock after the edge of `cycle`.
fn clock(b: &mut Bench, on: bool, cycle: u64) -> Result<(), Fault> {
    b.at(cycle).mcu.write(RCC_APBENR1, Size::Word, if on { TIM3EN } else { 0 })
}

/// RCC refusing to stop the clock.
fn refused(what: &'static str) -> Result<(), Fault> {
    Err(in_u1(ComponentFault::Peripheral {
        peripheral: "RCC".into(),
        fault: PeripheralFault::Unmodelled { what },
    }))
}

/// The counter, the prescaler and the output stand still without the clock, and
/// go on where they were. That is a finding, as firmware that means to stop the
/// counter clears CEN.
#[test]
fn a_running_counter_stands_still_without_its_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.channel(1, mode::PWM1, 30).set(reg::ARR, 99).set(reg::PSC, 2).set(reg::EGR, UG);
    b.at(100).set(reg::CR1, CEN);
    // CNT is 16 from cycle 148, and the prescaler has counted 2.
    clock(&mut b, false, 150).unwrap();
    clock(&mut b, true, 1000).unwrap();
    assert_eq!((b.at(1000 + 6).cnt(), b.at(1000 + 7).cnt()), (18, 19), "3 a step, from 150");
    // The falling edge of OC1 at CNT = 30, 90 cycles after 100.
    b.at(1100);
    assert_eq!(b.history(1).last(), Some(&(1000 + 40, Level::Low)));
    let findings = b.mcu.sim.findings();
    assert_eq!(findings.len(), 1);
    assert_eq!((findings[0].kind, findings[0].by), (FindingKind::ClockStopped, "a timer"));
}

/// An interrupt that the counter requested before its clock stopped stays
/// requested, and none comes meanwhile.
#[test]
fn a_timer_requests_nothing_new_without_its_clock() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::ClockStopped);
    b.set(reg::ARR, 59).set(reg::DIER, UIE).at(100).set(reg::CR1, CEN);
    clock(&mut b, false, 150).unwrap();
    b.at(500);
    assert!(!b.requested(500));
    clock(&mut b, true, 600).unwrap();
    assert!(!b.at(610).requested(610));
    assert!(b.at(611).requested(611));
    clock(&mut b, false, 612).unwrap();
    assert!(b.at(700).requested(700));
}

/// A timer that does not count may lose its clock, and has its registers when
/// it is back.
#[test]
fn an_idle_timer_keeps_its_registers_without_its_clock() {
    let mut b = bench();
    b.at(50).set(reg::ARR, 1234).set(reg::CCR1, 56);
    clock(&mut b, false, 100).unwrap();
    clock(&mut b, true, 200).unwrap();
    assert_eq!((b.at(202).read(reg::ARR), b.read(reg::CCR1)), (1234, 56));
    assert!(b.mcu.sim.findings().is_empty());
}

/// RM0490 rev 6 section 18.3.5: the inputs are sampled with the timer's clock,
/// so that a pulse without it is lost. The first sample after it sees the level
/// that is there then.
#[test]
fn an_idle_timer_misses_a_trigger_without_its_clock() {
    for stays in [false, true] {
        let mut b = bench();
        b.drive(1, Drive::Low, 40).at(50).set(reg::CCMR1, 0b01);
        b.set(reg::SMCR, smcr(sms::TRIGGER, ts::TI1FP1));
        clock(&mut b, false, 100).unwrap();
        b.drive(1, Drive::High, 150);
        if !stays {
            b.drive(1, Drive::Low, 160);
        }
        clock(&mut b, true, 200).unwrap();
        let expected = if stays { (TIF, CEN) } else { (0, 0) };
        assert_eq!((b.at(210).sr() & TIF, b.read(reg::CR1) & CEN), expected, "{stays}");
    }
}

/// What a timer does at the edges of its inputs, or with a DMA, is not modelled
/// without its clock.
#[test]
fn a_timer_that_would_miss_edges_keeps_its_clock() {
    let mut b = bench();
    b.capture(1, 0b01, 0);
    let what = "stopping the clock of a timer with a channel that captures";
    assert_eq!(clock(&mut b, false, 110), refused(what));
    b.set(reg::CCER, 0).set(reg::CR1, 0);
    assert_eq!(clock(&mut b, false, 120), Ok(()));

    let mut b = bench();
    b.drive(1, Drive::Low, 40).at(50).set(reg::CCMR1, 0b01);
    b.set(reg::SMCR, smcr(sms::RESET, ts::TI1FP1)).set(reg::CR1, CEN);
    let what = "stopping the clock of a running timer that follows a trigger";
    assert_eq!(clock(&mut b, false, 110), refused(what));

    let mut b = bench();
    b.set(reg::DIER, UDE).at(50).set(reg::EGR, UG);
    let what = "stopping the clock of a timer that requests a DMA transfer";
    assert_eq!(clock(&mut b, false, 110), refused(what));
}

/// With PCLK at HCLK / 4, a cycle of the timer's clock is two of HCLK. The gate
/// is after the prescaler (RM0490 rev 6 figure 9), whose phase the timer would
/// have to keep.
#[test]
fn a_running_timer_on_a_divided_clock_keeps_it() {
    let mut b = bench();
    b.mcu.write(RCC_CFGR, Size::Word, 0b101 << 12).unwrap();
    b.at(100).set(reg::CR1, CEN);
    let what = "stopping the clock of a running timer with an APB prescaler above 2";
    assert_eq!(clock(&mut b, false, 110), refused(what));
    b.set(reg::CR1, 0);
    assert_eq!(clock(&mut b, false, 120), Ok(()));
}
