//! The PY32L090's timers: PY32L090 Reference Manual (Chinese) V0.2 chapters 17
//! to 21. Its PWM timer is [`crate::pwm`].
//!
//! TIM1, TIM2, TIM3, TIM16 and TIM17 are like the PY32F032's (see
//! [`super::f032`]), with TIMx_TISEL, TIMx_AF1 and TIMx_AF2 for the sources of
//! the inputs. TIM1 has no channels 5 and 6. TIM15, TIM6 and TIM7 are like the
//! PY32F040's (see [`super::f040`]), and TIM15 has an ETR.
//!
//! TIM2 and TIM6 have 32-bit counters. Section 21.4.8 gives TIM6_ARR 0xFFFF
//! after reset all the same.
//!
//! Table 17-2 and those of sections 18.4.3 and 19.4.3 have TIM16's and TIM17's
//! OC1 as "ITR0 (TS=100)" and "ITR1 (TS=101)", which the field TS gives TI1F_ED
//! and TI1FP1. The model takes them as TS 01000 and 01001, as that field and
//! Puya's HAL have ITR4 and ITR5.
// TODO: check on hardware which TS selects TIM16's and TIM17's OC1.
//!
//! The voltage detector breaks TIM1, TIM15, TIM16 and TIM17 through SYSCFG (see
//! [`crate::syscfg::l090`]). On TIM1 that sets SBIF, whatever BKE says, by
//! figure 17-39.
//!
//! Not modelled, and a fault:
//!
//! - A break that is active low, or that has a filter, with more than one of
//!   its pin and the comparators as sources.
//! - The trigger output of TIM1, TIM2 and TIM3 as the encoder's clock, MMS
//!   1000.
//! - The failure of the LSE as TI1 of TIM15, TIM16 and TIM17, and the RTC's
//!   alarm as that of TIM16 and TIM17. The manual does not say what signals
//!   these are.

use microsim_stm32::timer::{
    self, BKCMPE, BKCMPP, BKINE, BKINP, Capabilities, ETRSEL, Generation, MSM, SMS, TS, TiSource,
    Tisel, reg,
};
use microsim_stm32::{Context, Description, Direction, ModelledRegister, PeripheralDescription};

use super::{f032, f040, register};
use crate::comp;

/// The comparators' outputs for the timers.
const COMP1: TiSource = TiSource::Signal(comp::timer_input_of(0));
const COMP2: TiSource = TiSource::Signal(comp::timer_input_of(1));
/// ETP, ECE, ETPS and ETF in TIMx_SMCR.
const ETR: u32 = 0xFF00;
const LSE_FAILURE: TiSource =
    TiSource::Unmodelled("the failure of the LSE as the timer's TI1 (TIMx_TISEL TI1SEL)");

/// TIM1 (chapter 17).
pub const TIM1: Capabilities = Capabilities {
    channels: 4,
    // Section 17.4.2, which has MMS 1000 too.
    cr2: super::TIM1.cr2 | timer::MMS_3,
    // Table 17-2.
    triggers: [None, Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM15_TRGO")],
    // Section 17.4.20 has neither PWM_PHS_EN nor INTR_SEL.
    unmodelled: &[f032::ENCODER_CLOCK],
    ..f032::TIM1
};

/// TIM3 (chapter 18).
pub const TIM3: Capabilities = Capabilities {
    // Section 18.4.3.
    triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), None, Some("TIM15_TRGO")],
    // Section 18.4.17: 0101 is the other timer's pin.
    etr_sources: &[(0b0001, COMP1), (0b0010, COMP2), (0b0101, TiSource::Signal("TIM2_ETR"))],
    ..f032::TIM3
};

/// TIM2 (chapter 18): TIM3 with a 32-bit counter.
pub const TIM2: Capabilities = Capabilities {
    counter: 0xFFFF_FFFF,
    // Section 18.4.11.
    reload: 0xFFFF_FFFF,
    triggers: [Some("TIM1_TRGO"), None, Some("TIM3_TRGO"), Some("TIM15_TRGO")],
    etr_sources: &[(0b0001, COMP1), (0b0010, COMP2), (0b0101, TiSource::Signal("TIM3_ETR"))],
    ..TIM3
};

/// TIM6 (chapter 21), a basic timer with a 32-bit counter.
pub const TIM6: Capabilities = Capabilities { counter: 0xFFFF_FFFF, ..f040::TIM6 };

/// TIM7 (chapter 21), the basic timer with one of 16 bits.
pub const TIM7: Capabilities = f040::TIM6;

/// TIM15 (chapter 19).
pub const TIM15: Capabilities = Capabilities {
    // Section 19.4.3.
    smcr: ETR | SMS | TS | MSM,
    // Table 19-1.
    triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), Some("TIM3_TRGO"), None],
    further_triggers: &[Some("TIM16_CH1"), Some("TIM17_CH1")],
    // Section 19.4.5.
    shows_edges: false,
    // Section 19.4.17.
    af1: Some(BKINE | BKCMPE | BKINP | BKCMPP | ETRSEL),
    etr_sources: f032::TIM1.etr_sources,
    break_signals: f032::TIM16.break_signals,
    // Section 19.4.16: TI2SEL has the comparators the other way round.
    tisel: Tisel::Sources(&[
        &[(0b0001, LSE_FAILURE), (0b0010, COMP1), (0b0011, COMP2)],
        &[(0b0001, COMP2), (0b0010, COMP1)],
    ]),
    generation: Generation::Rearranged,
    ..f040::TIM15_E
};

/// TIM16 and TIM17 (chapter 20).
pub const TIM16: Capabilities = Capabilities {
    // Section 20.3.4.
    shows_edges: false,
    ..f032::TIM16
};

/// The registers of TIM1, with the reset values of section 17.4.
pub const TIM1_REGISTERS: &[ModelledRegister] = &[
    register("CR1", 0x00, 0),
    register("CR2", 0x04, 0),
    register("SMCR", 0x08, 0),
    register("DIER", 0x0C, 0),
    register("SR", 0x10, 0),
    register("EGR", 0x14, 0),
    register("CCMR1", 0x18, 0),
    register("CCMR2", 0x1C, 0),
    register("CCER", 0x20, 0),
    register("CNT", 0x24, 0),
    register("PSC", 0x28, 0),
    register("ARR", 0x2C, 0xFFFF),
    register("RCR", 0x30, 0),
    register("CCR1", 0x34, 0),
    register("CCR2", 0x38, 0),
    register("CCR3", 0x3C, 0),
    register("CCR4", 0x40, 0),
    register("BDTR", 0x44, 0),
    register("TISEL", 0x5C, 0),
    register("AF1", 0x60, 1),
    register("AF2", 0x64, 0),
    register("DCR", 0x3DC, 0),
    register("DMAR", 0x3E0, 0),
];

/// The registers of TIM2, with the reset values of section 18.4. TIM3's are the
/// PY32F032's.
pub const TIM2_REGISTERS: &[ModelledRegister] = &{
    let mut registers = [f032::TIM3_REGISTERS[0]; f032::TIM3_REGISTERS.len()];
    let mut index = 0;
    while index < registers.len() {
        registers[index] = f032::TIM3_REGISTERS[index];
        if registers[index].offset == reg::ARR {
            registers[index].reset = Some(0xFFFF_FFFF);
        }
        index += 1;
    }
    registers
};

/// The registers of TIM15, with the reset values of section 19.4.
pub const TIM15_REGISTERS: &[ModelledRegister] = &[
    register("CR1", 0x00, 0),
    register("CR2", 0x04, 0),
    register("SMCR", 0x08, 0),
    register("DIER", 0x0C, 0),
    register("SR", 0x10, 0),
    register("EGR", 0x14, 0),
    register("CCMR1", 0x18, 0),
    register("CCER", 0x20, 0),
    register("CNT", 0x24, 0),
    register("PSC", 0x28, 0),
    register("ARR", 0x2C, 0xFFFF),
    register("RCR", 0x30, 0),
    register("CCR1", 0x34, 0),
    register("CCR2", 0x38, 0),
    register("BDTR", 0x44, 0),
    register("TISEL", 0x5C, 0),
    register("AF1", 0x60, 1),
    register("DCR", 0x3DC, 0),
    register("DMAR", 0x3E0, 0),
];

/// The signals of TIM15.
pub const TIM15_SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("CH1N", Direction::Out),
    ("ETR", Direction::In),
    ("BKIN", Direction::In),
];

/// Add TIM1.
pub fn tim1_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM1, description, cx);
}

/// Add TIM2.
pub fn tim2_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM2, description, cx);
}

/// Add TIM3.
pub fn tim3_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM3, description, cx);
}

/// Add TIM6.
pub fn tim6_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM6, description, cx);
}

/// Add TIM7.
pub fn tim7_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM7, description, cx);
}

/// Add TIM15.
pub fn tim15_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM15, description, cx);
}

/// Add TIM16 or TIM17.
pub fn tim16_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM16, description, cx);
}
