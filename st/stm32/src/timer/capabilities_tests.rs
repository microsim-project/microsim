//! Tests of the timers' capability tables against their register lists.

use super::*;

/// Each C0 timer with the registers it lists.
const C0: &[(&str, &Capabilities, &[ModelledRegister])] = &[
    ("TIM1", &c0::TIM1, TIM1_REGISTERS),
    ("TIM3", &c0::TIM3, TIM3_REGISTERS),
    ("TIM14", &c0::TIM14, TIM14_REGISTERS),
    ("TIM16", &c0::TIM16, TIM16_REGISTERS),
];

/// The reset value of the register at `offset`, if the list has it.
fn reset(registers: &[ModelledRegister], offset: u32) -> Option<u32> {
    registers.iter().find(|register| register.offset == offset).and_then(|register| register.reset)
}

#[test]
fn a_timer_lists_the_registers_its_capabilities_name() {
    for &(name, caps, registers) in C0 {
        let has = |offset| reset(registers, offset).is_some();
        assert_eq!(has(reg::CR2), caps.cr2 != 0, "{name} CR2");
        assert_eq!(has(reg::SMCR), caps.slave, "{name} SMCR");
        assert_eq!(has(reg::DCR) && has(reg::DMAR), caps.dma, "{name} DCR and DMAR");
        assert_eq!(has(reg::RCR), caps.rcr != 0, "{name} RCR");
        assert_eq!(has(reg::BDTR), caps.breaks(), "{name} BDTR");
        assert_eq!(has(reg::AF1), caps.af1.is_some(), "{name} AF1");
        assert_eq!(has(reg::AF2), caps.af2 != 0, "{name} AF2");
        assert_eq!(has(reg::CCMR2), caps.channels > 2, "{name} CCMR2");
        assert_eq!(has(reg::CCMR3), caps.channels > 4, "{name} CCMR3");
        for channel in 1..=6 {
            assert_eq!(has(reg::ccr(channel)), channel <= caps.channels, "{name} CCR{channel}");
        }
        assert_eq!(reset(registers, reg::ARR), Some(caps.counter), "{name} ARR");
    }
}

#[test]
fn a_timers_break_inputs_reset_enabled() {
    for &(name, caps, registers) in C0 {
        let enabled = |offset, bit| reset(registers, offset).map(|value| value & bit != 0);
        if caps.break_inputs > 0 {
            assert_eq!(enabled(reg::AF1, BKINE), Some(true), "{name} BKINE");
        }
        if caps.break_inputs > 1 {
            assert_eq!(enabled(reg::AF2, BK2INE), Some(true), "{name} BK2INE");
        }
    }
}

#[test]
fn a_timers_outputs_and_breaks_agree() {
    for &(name, caps, _) in C0 {
        assert!(caps.pins <= caps.channels, "{name} pins");
        assert!(caps.complementary <= caps.pins, "{name} complementary outputs");
        assert_eq!(caps.break_inputs > 0, caps.breaks(), "{name} break inputs");
        assert_eq!(caps.complementary > 0, caps.breaks(), "{name} complementary outputs");
        assert_eq!(caps.af2 != 0, caps.break_inputs > 1, "{name} AF2");
    }
}
