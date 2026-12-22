//! Tests of the commutation event and the DMA requests on it and on the
//! trigger, RM0490 rev 6 sections 17.3.19, 17.4.2, 17.4.4 and 17.4.6, on TIM1
//! of the STM32C031 with TIM3 as its trigger.
//!
//! The bench is that of `tim1_tests.rs`: a counter enabled at cycle 100 with
//! PSC = 0 steps at 101, 102 and so on.

use microsim_core::sim::net::Level::{Floating, High, Low};

use super::slave::sms;
use super::slave_tests::smcr;
use super::tim1_tests::{Bench, IRQ_TIM1_BRK_UP_TRG_COM, bench, refused};
use super::*;

const TIM3: u32 = 0x4000_0400;
/// ITR2 of TIM1, TIM3's TRGO (table 81).
const ITR2: u32 = 2;

/// TIM1 with MOE and OSSR set, and TIM3 clocked with its UG giving a pulse on
/// TRGO.
fn motor() -> Bench {
    let mut b = bench();
    b.mcu.write(0x4002_103C, Size::Word, 1 << 1).unwrap(); // RCC_APBENR1: TIM3
    b.set(reg::BDTR, MOE | OSSR);
    b
}

/// A rising edge of TRGI, at `cycle`.
fn trigger(b: &mut Bench, cycle: u64) {
    b.at(cycle).mcu.write(TIM3 + reg::EGR, Size::Word, UG).unwrap();
    b.at(cycle + 5);
}

fn flags(b: &mut Bench) -> u32 {
    b.read(reg::SR) & (COMIF | TIF)
}

/// The level of a DMA request.
fn request(b: &Bench, signal: &str) -> Level {
    b.mcu.nets().level(b.mcu.nets().find(signal).unwrap())
}

/// RM0490 rev 6 section 17.3.19: "The preload bits are transferred to the
/// shadow bits at the COM commutation event. Thus one can program in advance
/// the configuration for the next step and change the configuration of all the
/// channels at the same time."
#[test]
fn a_commutation_event_changes_all_channels_at_once() {
    let mut b = motor();
    b.set(reg::CCMR1, ocm(1, mode::FORCE_ACTIVE) | ocm(2, mode::FORCE_ACTIVE));
    b.set(reg::CCER, cce(1)).set(reg::CR2, CCPC);
    let before = b.levels();
    assert_eq!(before, ([High, Floating, Floating], [Low, Floating, Floating]));
    b.set(reg::CCMR1, ocm(1, mode::FORCE_INACTIVE) | ocm(2, mode::FORCE_ACTIVE));
    b.set(reg::CCER, cce(1) | cce(2));
    b.at(100);
    assert_eq!((b.levels(), flags(&mut b)), (before, 0));
    b.set(reg::EGR, COMG);
    assert_eq!(b.levels(), ([Low, High, Floating], [Low, Low, Floating]));
    assert_eq!(flags(&mut b), COMIF);
}

/// RM0490 rev 6 figure 106, example 1: a channel in PWM mode is written to be
/// forced inactive, and its output goes on with the PWM until the COM event.
#[test]
fn pwm_goes_on_until_the_commutation_event() {
    let mut b = motor();
    b.set(reg::ARR, 9).set(reg::CCR1, 6).set(reg::CCMR1, ocm(1, mode::PWM1));
    b.set(reg::CR2, CCPC).set(reg::CCER, cce(1)).set(reg::EGR, COMG);
    b.at(100).set(reg::CR1, CEN).at(112).set(reg::CCMR1, ocm(1, mode::FORCE_INACTIVE));
    b.at(123).set(reg::EGR, COMG).at(150);
    let expected = [(106, Low), (110, High), (116, Low), (120, High), (123, Low)];
    let changes = b.history(1);
    assert_eq!(changes[changes.len() - 5..], expected);
}

/// RM0490 rev 6 figure 106, example 2: from OCx enabled and forced inactive to
/// OCxN enabled and forced active.
#[test]
fn a_commutation_event_moves_the_drive_to_the_complementary_output() {
    let mut b = motor();
    b.set(reg::CCMR1, ocm(1, mode::FORCE_INACTIVE)).set(reg::CCER, cce(1)).set(reg::CR2, CCPC);
    b.set(reg::CCER, CC1NE).set(reg::CCMR1, ocm(1, mode::FORCE_ACTIVE));
    assert_eq!((b.levels().0[0], b.levels().1[0]), (Low, Low));
    b.set(reg::EGR, COMG);
    assert_eq!((b.levels().0[0], b.levels().1[0]), (Low, High));
}

/// RM0490 rev 6 section 17.4.11: CCxP and CCxNP are preloaded too: they "take
/// the new value from the preloaded bit only when a Commutation event is
/// generated".
#[test]
fn the_polarities_wait_for_the_commutation_event() {
    let mut b = motor();
    b.set(reg::CCMR1, ocm(1, mode::FORCE_ACTIVE)).set(reg::CCER, CC1E).set(reg::CR2, CCPC);
    b.set(reg::CCER, CC1E | CC1P | CC1NP);
    assert_eq!((b.levels().0[0], b.levels().1[0]), (High, Low));
    b.set(reg::EGR, COMG);
    assert_eq!((b.levels().0[0], b.levels().1[0]), (Low, High));
}

/// RM0490 rev 6 section 17.4.2: CCPC "acts only on channels that have a
/// complementary output", which channel 4 has not.
#[test]
fn a_channel_without_a_complementary_output_has_no_preload() {
    let mut b = motor();
    b.set(reg::CR2, CCPC).set(reg::CCMR2, ocm(4, mode::FORCE_ACTIVE) | ocm(3, mode::FORCE_ACTIVE));
    b.set(reg::CCER, cce(4) | cce(3));
    assert_eq!((b.level(4), b.level(3)), (High, Floating));
}

/// A preload register reads back what was written, as firmware that changes
/// single bits needs. RM0490 rev 6 section 17.4.8 has the preloaded and the
/// active bits as different ones.
#[test]
fn the_registers_read_as_written_before_the_commutation_event() {
    let mut b = motor();
    let ccmr1 = ocm(1, mode::PWM1) | ocm(2, mode::PWM2);
    b.set(reg::CR2, CCPC).set(reg::CCMR1, ccmr1).set(reg::CCER, cce(1) | CC1NE);
    assert_eq!((b.read(reg::CCMR1), b.read(reg::CCER)), (ccmr1, cce(1) | CC1NE));
}

/// RM0490 rev 6 section 17.4.2, CCPC 0: "CCxE, CCxNE and OCxM bits are not
/// preloaded".
#[test]
fn without_ccpc_the_written_bits_act() {
    let mut b = motor();
    b.set(reg::CR2, CCPC).set(reg::CCMR1, ocm(1, mode::FORCE_ACTIVE)).set(reg::CCER, CC1E);
    assert_eq!(b.level(1), Floating);
    b.set(reg::CR2, 0);
    assert_eq!((b.level(1), flags(&mut b)), (High, 0));
}

/// RM0490 rev 6 section 17.4.2: with CCUS the bits "are updated by setting the
/// COMG bit or when an rising edge occurs on TRGI", and without it "by setting
/// the COMG bit only". Section 17.4.5: TIF is set only "when the slave mode
/// controller is enabled".
#[test]
fn with_ccus_a_trigger_is_a_commutation_event() {
    for (cr2, sms, expected) in [
        (CCPC, sms::DISABLED, (Floating, 0)),
        (CCPC | CCUS, sms::DISABLED, (High, COMIF)),
        (CCPC, sms::RESET, (Floating, TIF)),
        (CCPC | CCUS, sms::RESET, (High, COMIF | TIF)),
        (CCPC | CCUS, sms::GATED, (High, COMIF)),
    ] {
        let mut b = motor();
        b.set(reg::SMCR, smcr(sms, ITR2)).set(reg::CR2, cr2);
        b.set(reg::CCMR1, ocm(1, mode::FORCE_ACTIVE)).set(reg::CCER, CC1E);
        assert_eq!(b.at(90).level(1), Floating);
        trigger(&mut b, 100);
        assert_eq!((b.level(1), flags(&mut b)), expected, "CR2 {cr2:#x}, SMS {sms:#b}");
        b.set(reg::EGR, COMG);
        assert_eq!((b.level(1), flags(&mut b) & COMIF), (High, COMIF));
    }
}

/// RM0490 rev 6 table 56: the commutation is one of the sources of
/// TIM1_BRK_UP_TRG_COM, and section 9.1.17 shows it as TIM1_CCU, bit 0.
#[test]
fn comie_enables_the_interrupt_of_the_commutation_event() {
    let mut b = motor();
    b.mcu.write(0x4002_1040, Size::Word, 1 | 1 << 11).unwrap(); // RCC_APBENR2: SYSCFG, TIM1
    b.set(reg::CR2, CCPC).at(100).set(reg::EGR, COMG);
    assert!(!b.requested(IRQ_TIM1_BRK_UP_TRG_COM, 101));
    b.set(reg::DIER, COMIE).at(101);
    assert!(b.requested(IRQ_TIM1_BRK_UP_TRG_COM, 101));
    assert_eq!(b.mcu.read(0x4001_0080 + 4 * 13, Size::Word), Ok(1), "SYSCFG_ITLINE13");
    b.set(reg::SR, !COMIF);
    assert!(!b.requested(IRQ_TIM1_BRK_UP_TRG_COM, 101));
}

/// RM0490 rev 6 section 17.4.4: COMDE and TDE enable the DMA requests of the
/// commutation event and of the trigger, which share a request line of
/// the DMAMUX (table 49).
#[test]
fn the_commutation_and_the_trigger_request_the_dma() {
    for (dier, egr, expected) in [
        (COMDE, COMG, High),
        (COMDE, TG, Low),
        (TDE, TG, High),
        (TDE, COMG, Low),
        (0, COMG | TG, Low),
    ] {
        let mut b = motor();
        b.set(reg::CR2, CCPC).set(reg::DIER, dier).set(reg::EGR, egr);
        assert_eq!(request(&b, "TIM1_TRGI_COM_DMA"), expected, "DIER {dier:#x}, EGR {egr:#x}");
    }
}

/// A commutation event that a trigger makes has nowhere to report a setting
/// that is not modelled, so the write that prepares it does. RM0490 rev 6
/// sections 17.3.16 and 17.4.20 differ on the level that the outputs have after
/// software clears MOE with AOE set.
#[test]
fn settings_are_checked_before_the_commutation_event() {
    let idle = "an active timer idle level (OISx, OISxN) after clearing MOE with AOE set";
    let mut b = bench();
    b.set(reg::BDTR, MOE | AOE | OSSI).at(50).set(reg::BDTR, AOE | OSSI);
    b.set(reg::CR2, CCPC).set(reg::CCER, 0);
    assert_eq!(b.write(reg::CCER, CC1E | CC1P), refused(idle));
    b.set(reg::BDTR, MOE).set(reg::CCER, CC1E | CC1P).at(100);
    assert_eq!(b.write(reg::BDTR, AOE | OSSI), refused(idle));
    assert_eq!(b.write(reg::CR2, 0), Ok(()));
}

/// RM0490 rev 6 section 17.4.6: "When CCPC bit is set, it allows CCxE, CCxNE
/// and OCxM bits to be updated". Whether COMG without it sets COMIF is not
/// said. Neither is which bits of TIMx_CCMRx are preloaded as CCxS changes.
#[test]
fn undocumented_commutations_are_faults() {
    let mut b = motor();
    let without = "the timer commutation event (COMG) without CCPC set";
    assert_eq!(b.write(reg::EGR, COMG), refused(without));
    b.set(reg::CR2, CCPC);
    let changes = "changing TIMx_CCMRx CCxS while CCPC preloads the channel";
    assert_eq!(b.write(reg::CCMR1, 0b01), refused(changes));
    // Table 81: TIM1 of the STM32C031 has no ITR0, which TS selects.
    let absent = "an internal trigger that the timer does not have (TIMx_SMCR TS)";
    assert_eq!(b.write(reg::CR2, CCPC | CCUS), refused(absent));
    b.set(reg::SMCR, smcr(0, ITR2)).set(reg::CR2, CCPC | CCUS);
    let used = "changing TIMx_SMCR TS while the timer uses the trigger";
    assert_eq!(b.write(reg::SMCR, 0), refused(used));
}
