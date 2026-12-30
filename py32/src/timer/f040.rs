//! The PY32F040's timers: PY32F040 Reference Manual V0.2 chapters 19 to 23.
//!
//! TIM1, TIM3, TIM14, TIM16 and TIM17 are the PY32F030's (see [`super`]), and
//! TIM2, TIM6, TIM7 and TIM15 are like the STM32G0's of those names without
//! what is newer. TIMx_SR shows whether a channel captured at a rising or a
//! falling edge, as on the PY32F002B.
//!
//! TIM2 has a 32-bit counter (section 20.2 and table 2-3 of PY32F040 Datasheet
//! V1.1). Sections 20.4.10 to 20.4.16 describe TIMx_CNT, TIMx_ARR and
//! TIMx_CCRx for TIM2 and TIM3 together, with 16 bits and 0xFFFF in TIMx_ARR
//! after reset. The model takes the width from the former, and TIM2's reset
//! value from the latter.
//!
//! The voltage detector and the comparators break TIM1, TIM15, TIM16 and TIM17
//! through SYSCFG, which also gives other timers a comparator as an input, as
//! ETR or as OCREF clear (see [`crate::syscfg::f040`]).
//!
//! TIM2 and TIM3 have no TIMx_RCR, but Puya's HAL writes it as it sets up a
//! timer. Its place reads as 0 and takes only 0, as TIMx_SMCR's does on TIM6
//! and TIM7 too.
//!
//! Application note AN1034E V1.7 section 13 has two errata that version C fixes
//! (see [`crate::Config::revision`]). TIM3's ETR is disabled before it, so
//! using it is a fault. And the break "must not be used" when "the polarity of
//! PWM and the idle state are the same, and the polarity of PWMN and the idle
//! state are different". The model takes that as a complementary pair of which
//! one output idles active and the other inactive, either way round, and
//! reports it.
//!
//! The PY32F040-E's timers are those of version C but for this, by the
//! PY32F040-E Reference Manual V0.2 chapters 20 to 24: TIM2 has 32 bits in
//! TIMx_ARR too, all of them set after reset, and other timers trigger TIM15.
//! RCC can have them run on PCLK alone (see [`crate::rcc`]). No document says
//! that this chip has the errata fixed, but AN1034E is not about it, and its
//! manual has TIM3's ETR without a restriction.
// TODO: check that on hardware.
//!
//! Not modelled, and a fault: what the PY32F030's timers lack too.
// TODO: measure on hardware what TIM2's TIMx_ARR is after reset, and what the
// place of TIM2's and TIM3's TIMx_RCR reads.
// TODO: check on hardware whether TIM1's and TIM15's CC1IF rises as CEN is set:
// "When CEN is turned on, this bit is also set" in sections 19.4.5 and 23.7.5,
// but in none of the other timers', nor in the PY32F030's manual. The model
// sets it at a match alone.
// TODO: check on hardware which idle states the break fails with before version
// C, and how.

use microsim_stm32::timer::{
    self, ARPE, CCDS, CCPC, CCUS, CEN, CKD, COMDE, COMIE, Capabilities, ClearInput, MMS, MSM, OPM,
    SMS, TDE, TIE, UDIS, UIE, URS, ccde, ccie, g0, ois, oisn, reg,
};
use microsim_stm32::{Context, Description, Direction, ModelledRegister, PeripheralDescription};

use super::{BDTR, TS, register};

/// TIM1 (chapter 19).
pub const TIM1: Capabilities = Capabilities {
    // Table 19-2. TIM17 has no TRGO, though the table calls it TIM17_TRGO:
    // section 23.7.3 has TIM17's OC1 for TIM15. The field TS in section 19.4.3
    // reserves ITR1, and in the Chinese manual V0.4 ITR0 too, but the tables
    // of both have all four.
    triggers: [Some("TIM15_TRGO"), Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM17_CH1")],
    // Section 10.1.1: ETR_SRC_TIM1 and TIM1_IC1_SRC in SYSCFG_CFGR1.
    external_trigger: true,
    selected_input: Some(1),
    // Section 10.1.2: SYSCFG_CFGR2 connects the comparators to OCREF_CLR.
    clear_input: ClearInput::Signal,
    // Section 19.4.5.
    shows_edges: true,
    misidles: true,
    ..super::TIM1
};
/// TIM1 from version C on.
pub const TIM1_C: Capabilities = Capabilities { misidles: false, ..TIM1 };

/// ETF, ETPS, ECE and ETP in TIMx_SMCR (section 20.4.3).
const ETR: u32 = 0xFF00;

/// TIM3 (chapter 20).
pub const TIM3: Capabilities = Capabilities {
    // Table 20-2.
    triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), Some("TIM15_TRGO"), Some("TIM14_CH1")],
    // Section 10.1.1: TIM3_IC1_SRC in SYSCFG_CFGR1.
    selected_input: Some(1),
    // Section 10.1.2.
    clear_input: ClearInput::Signal,
    // Section 20.4.5.
    shows_edges: true,
    null_rcr: true,
    unmodelled: &[(
        reg::SMCR,
        ETR,
        "TIM3's ETR (TIMx_SMCR bits 15 to 8), which AN1034E has disabled before version C",
    )],
    ..super::TIM3
};
/// TIM3 from version C on, with its ETR: sections 20.4.3 and 10.1.1.
pub const TIM3_C: Capabilities =
    Capabilities { smcr: 0xFFFF, external_trigger: true, unmodelled: &[], ..TIM3 };

/// TIM2 (chapter 20): TIM3 with a 32-bit counter and an ETR.
pub const TIM2: Capabilities = Capabilities {
    counter: 0xFFFF_FFFF,
    // Section 20.4.12.
    reload: 0xFFFF,
    // Section 20.4.3. TS 111 is ETRF in the Chinese manual V0.4 and reserved in
    // the English one, whose section 20.3.13 has ETR as a trigger.
    smcr: 0xFFFF,
    // Section 10.1.1: ETR_SRC_TIM2 and TIM2_IC4_SRC in SYSCFG_CFGR1.
    external_trigger: true,
    selected_input: Some(4),
    // Table 20-2.
    triggers: [Some("TIM1_TRGO"), Some("TIM15_TRGO"), Some("TIM3_TRGO"), Some("TIM14_CH1")],
    unmodelled: &[],
    ..TIM3
};

/// TIM2 of the PY32F040-E: PY32F040-E Reference Manual V0.2 section 21.4.12.
pub const TIM2_E: Capabilities = Capabilities { reload: 0xFFFF_FFFF, ..TIM2 };

/// The registers of TIM2 of the PY32F040-E: PY32F040-E Reference Manual V0.2
/// section 21.4.
pub const TIM2_E_REGISTERS: &[ModelledRegister] = &{
    let mut registers = [super::TIM3_REGISTERS[0]; super::TIM3_REGISTERS.len()];
    let mut index = 0;
    while index < registers.len() {
        registers[index] = super::TIM3_REGISTERS[index];
        if registers[index].offset == reg::ARR {
            registers[index].reset = Some(0xFFFF_FFFF);
        }
        index += 1;
    }
    registers
};

/// TIM6 and TIM7 (chapter 21), the basic timers.
pub const TIM6: Capabilities = Capabilities {
    // Section 21.4.1.
    cr1: CEN | UDIS | URS | OPM | ARPE,
    misses_matches: false,
    null_smcr: true,
    without_clock: true,
    ..g0::TIM6
};

/// TIM14 (chapter 22).
pub const TIM14: Capabilities = Capabilities {
    // Section 22.4.3 of the Chinese manual V0.4 and the register map in section
    // 22.4.12 of the English one, whose section 22.4.3 reserves them.
    shows_edges: true,
    ..super::TIM14
};

/// TIM15 (section 23.7): two channels counting up, of which the first has a
/// complementary output.
pub const TIM15: Capabilities = Capabilities {
    // Section 23.7.1.
    cr1: CEN | UDIS | URS | OPM | ARPE | CKD,
    // Section 23.7.3.
    smcr: SMS | TS | MSM,
    // The table of section 23.7.3, which is headed TIM1. The Chinese manual
    // V0.4 has the same in the field TS.
    triggers: [None, None, Some("TIM3_TRGO"), Some("TIM17_CH1")],
    // Section 23.7.7: OCxM is three bits.
    retriggerable: false,
    combined: false,
    // Section 23.7.2.
    cr2: CCPC | CCUS | CCDS | MMS | ois(1) | oisn(1) | ois(2),
    // Section 23.7.4.
    dier: UIE
        | ccie(1)
        | ccie(2)
        | COMIE
        | TIE
        | timer::BIE
        | timer::UDE
        | ccde(1)
        | ccde(2)
        | COMDE
        | TDE,
    // Section 10.1.3: TIM15_COM and TIM15_TRIG are requests of their own.
    event_requests: &[("COM", COMDE), ("TRGI", TDE)],
    bdtr: BDTR,
    // Section 10.1.2.
    internal_break: true,
    af1: None,
    break_comparators: 0,
    break_signals: &[],
    tisel: timer::Tisel::Absent,
    // The register map in section 23.7.18. Section 23.7.5 reserves them.
    shows_edges: true,
    misses_matches: false,
    misses_breaks: false,
    misidles: true,
    without_clock: true,
    ocm_3: false,
    ..g0::TIM15
};
/// TIM15 from version C on.
pub const TIM15_C: Capabilities = Capabilities { misidles: false, ..TIM15 };
/// TIM15 of the PY32F040-E.
pub const TIM15_E: Capabilities = Capabilities {
    // The table of PY32F040-E Reference Manual V0.2 section 24.7.3, and the
    // field TS there.
    triggers: [Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM16_CH1"), Some("TIM17_CH1")],
    ..TIM15_C
};

/// TIM16 and TIM17 (section 23.8).
pub const TIM16: Capabilities = Capabilities {
    // Section 23.8.2.
    cr2: CCUS | super::TIM16.cr2,
    // The register map in section 23.8.16. Section 23.8.4 reserves them.
    shows_edges: true,
    misidles: true,
    ..super::TIM16
};
/// TIM16 and TIM17 from version C on.
pub const TIM16_C: Capabilities = Capabilities { misidles: false, ..TIM16 };

/// The registers of TIM6 and TIM7, with the reset values of section 21.4.
pub const TIM6_REGISTERS: &[ModelledRegister] = &[
    register("CR1", reg::CR1, 0),
    register("CR2", reg::CR2, 0),
    register("DIER", reg::DIER, 0),
    register("SR", reg::SR, 0),
    register("EGR", reg::EGR, 0),
    register("CNT", reg::CNT, 0),
    register("PSC", reg::PSC, 0),
    register("ARR", reg::ARR, 0xFFFF),
];

/// The registers of TIM15, with the reset values of section 23.7.
pub const TIM15_REGISTERS: &[ModelledRegister] = &[
    register("CR1", reg::CR1, 0),
    register("CR2", reg::CR2, 0),
    register("SMCR", reg::SMCR, 0),
    register("DIER", reg::DIER, 0),
    register("SR", reg::SR, 0),
    register("EGR", reg::EGR, 0),
    register("CCMR1", reg::CCMR1, 0),
    register("CCER", reg::CCER, 0),
    register("CNT", reg::CNT, 0),
    register("PSC", reg::PSC, 0),
    register("ARR", reg::ARR, 0xFFFF),
    register("RCR", reg::RCR, 0),
    register("CCR1", reg::CCR1, 0),
    register("CCR2", reg::CCR2, 0),
    register("BDTR", reg::BDTR, 0),
    register("DCR", reg::DCR, 0),
    register("DMAR", reg::DMAR, 0),
];

/// The signals of TIM2 and TIM3.
pub const TIM2_SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("CH3", Direction::Both),
    ("CH4", Direction::Both),
    ("ETR", Direction::In),
];

/// The signals of TIM15.
pub const TIM15_SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("CH1N", Direction::Out),
    ("BKIN", Direction::In),
];

/// Whether the chip is of version C, which fixes the errata of AN1034E V1.7
/// section 13.
fn is_fixed(cx: &Context) -> bool {
    cx.is_revision(&["C"])
}

/// Add TIM1.
pub fn tim1_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(if is_fixed(cx) { &TIM1_C } else { &TIM1 }, description, cx);
}

/// Add TIM2.
pub fn tim2_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM2, description, cx);
}

/// Add TIM3.
pub fn tim3_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(if is_fixed(cx) { &TIM3_C } else { &TIM3 }, description, cx);
}

/// Add TIM6 or TIM7.
pub fn tim6_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM6, description, cx);
}

/// Add TIM14.
pub fn tim14_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM14, description, cx);
}

/// Add TIM15.
pub fn tim15_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(if is_fixed(cx) { &TIM15_C } else { &TIM15 }, description, cx);
}

/// Add TIM16 or TIM17.
pub fn tim16_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(if is_fixed(cx) { &TIM16_C } else { &TIM16 }, description, cx);
}

/// Add the PY32F040-E's TIM1.
pub fn e_tim1_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM1_C, description, cx);
}

/// Add the PY32F040-E's TIM2.
pub fn e_tim2_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM2_E, description, cx);
}

/// Add the PY32F040-E's TIM3.
pub fn e_tim3_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM3_C, description, cx);
}

/// Add the PY32F040-E's TIM15.
pub fn e_tim15_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM15_E, description, cx);
}

/// Add the PY32F040-E's TIM16 or TIM17.
pub fn e_tim16_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM16_C, description, cx);
}
