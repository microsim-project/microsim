//! Tests of the timers' capability tables against their register lists.

use super::*;

/// Each timer with the registers it lists.
const TIMERS: &[(&str, &Capabilities, &[ModelledRegister])] = &[
    ("C0 TIM1", &c0::TIM1, TIM1_REGISTERS),
    ("C0 TIM3", &c0::TIM3, TIM3_REGISTERS),
    ("C0 TIM14", &c0::TIM14, TIM14_REGISTERS),
    ("C0 TIM16", &c0::TIM16, TIM16_REGISTERS),
    ("G0 TIM1", &g0::TIM1, G0_TIM1_REGISTERS),
    ("G0 TIM2", &g0::TIM2, G0_TIM2_REGISTERS),
    ("G0 TIM3", &g0::TIM3, G0_TIM3_REGISTERS),
    ("G0 TIM6", &g0::TIM6, G0_TIM6_REGISTERS),
    ("G0 TIM14", &g0::TIM14, TIM14_REGISTERS),
    ("G0 TIM15", &g0::TIM15, G0_TIM15_REGISTERS),
    ("G0 TIM16", &g0::TIM16, TIM16_REGISTERS),
    ("G0 TIM17", &g0::TIM17, TIM16_REGISTERS),
    ("F4 TIM1", &f4::TIM1, F4_TIM1_REGISTERS),
    ("F4 TIM2", &f4::TIM2, F4_TIM2_REGISTERS),
    ("F4 TIM3", &f4::TIM3, F3_TIM3_REGISTERS),
    ("F4 TIM4", &f4::TIM4, F3_TIM3_REGISTERS),
    ("F4 TIM5", &f4::TIM5, F4_TIM2_REGISTERS),
    ("F4 TIM9", &f4::TIM9, F4_TIM9_REGISTERS),
    ("F4 TIM10", &f4::TIM10, F4_TIM10_REGISTERS),
    ("F4 TIM11", &f4::TIM11, F4_TIM11_REGISTERS),
];

/// The reset value of the register at `offset`, if the list has it.
fn reset(registers: &[ModelledRegister], offset: u32) -> Option<u32> {
    registers.iter().find(|register| register.offset == offset).and_then(|register| register.reset)
}

#[test]
fn a_timer_lists_the_registers_its_capabilities_name() {
    for &(name, caps, registers) in TIMERS {
        let has = |offset| reset(registers, offset).is_some();
        assert_eq!(has(reg::CR2), caps.cr2 != 0, "{name} CR2");
        assert_eq!(has(reg::SMCR), caps.slave(), "{name} SMCR");
        assert_eq!(has(reg::DCR), caps.burst, "{name} DCR");
        assert_eq!(has(reg::DMAR), caps.burst, "{name} DMAR");
        assert_eq!(has(reg::OR1), caps.or1 || caps.remapped(), "{name} OR1");
        assert_eq!(has(reg::TISEL), caps.tisel != Tisel::Absent, "{name} TISEL");
        assert_eq!(has(reg::CCMR1), caps.channels > 0, "{name} CCMR1");
        assert_eq!(has(reg::CCER), caps.channels > 0, "{name} CCER");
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
    for &(name, caps, registers) in TIMERS {
        let enabled = |offset, bit| reset(registers, offset).map(|value| value & bit != 0);
        if caps.break_inputs > 0 && caps.af1.is_some() {
            assert_eq!(enabled(reg::AF1, BKINE), Some(true), "{name} BKINE");
        }
        if caps.break_inputs > 1 {
            assert_eq!(enabled(reg::AF2, BK2INE), Some(true), "{name} BK2INE");
        }
    }
}

#[test]
fn a_timers_outputs_and_breaks_agree() {
    for &(name, caps, _) in TIMERS {
        assert!(caps.pins <= caps.channels, "{name} pins");
        assert!(caps.complementary <= caps.negated, "{name} CCxNP");
        assert!(caps.negated <= caps.pins, "{name} CCxNP on pins");
        assert!(caps.complementary <= caps.pins, "{name} complementary outputs");
        assert!(caps.dma || !caps.burst, "{name} DMA bursts");
        assert_eq!(caps.break_inputs > 0, caps.breaks(), "{name} break inputs");
        assert_eq!(caps.complementary > 0, caps.breaks(), "{name} complementary outputs");
        assert_eq!(caps.af2 != 0, caps.break_inputs > 1, "{name} AF2");
    }
}
