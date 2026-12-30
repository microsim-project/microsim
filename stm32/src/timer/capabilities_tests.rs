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

/// PY32F032 Reference Manual (Chinese) V0.3 chapters 17 to 19 have the
/// registers from TIMx_CCR5 on in the places that RM0456 rev 7 table 555 gives
/// those of the STM32U5, but none of what the STM32U5 adds.
#[test]
fn a_rearranged_timer_has_its_registers_in_the_places_of_the_second_generation() {
    let place = |offset| Generation::Rearranged.register(offset);
    for (offset, register) in [
        (0x24, reg::CNT),
        (0x48, reg::CCR5),
        (0x4C, reg::CCR6),
        (0x50, reg::CCMR3),
        (0x5C, reg::TISEL),
        (0x60, reg::AF1),
        (0x64, reg::AF2),
        (0x3DC, reg::DCR),
        (0x3E0, reg::DMAR),
    ] {
        assert_eq!(place(offset), Some(register), "{offset:#x}");
        assert_eq!(Generation::Second.register(offset), Some(register), "{offset:#x}");
    }
    let caps = Capabilities { generation: Generation::Rearranged, ..g0::TIM1 };
    assert_eq!(caps.bits(reg::CR1) & DITHEN, 0);
    assert_eq!(caps.bits(reg::DCR), DBL | DBA);
}

/// The same sections 17.4.5, 18.4.5 and 19.4.3: ICxIR are bits 18, 19, 24 and
/// 25 of TIMx_SR, and ICxIF bits 26 to 29.
#[test]
fn a_rearranged_timer_has_its_edge_flags_around_cc5if_and_cc6if() {
    let shown = Capabilities { shows_edges: true, ..g0::TIM1 };
    let caps = Capabilities { generation: Generation::Rearranged, ..shown };
    let flags = [1, 2, 3, 4].map(|n| caps.edge_flags(n).map(u32::trailing_zeros));
    assert_eq!(flags, [[18, 26], [19, 27], [24, 28], [25, 29]]);
    assert_eq!(caps.bits(reg::SR), 0x3F0F_FFFF);
    assert_eq!(Capabilities { pins: 1, channels: 1, ..caps }.bits(reg::SR), 0x0404_FFFF);
}
