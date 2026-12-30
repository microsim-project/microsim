//! The PY32F032's timers: PY32F032 Reference Manual (Chinese) V0.3 chapters 17
//! to 20.
//!
//! They are closer to the STM32G0's than to those of the other PY32s. TIM1 has
//! channels 5 and 6 inside, the retriggerable one-pulse modes and the combined
//! reset and trigger mode for them. TIMx_TISEL, TIMx_AF1 and TIMx_AF2 select
//! the sources of the inputs, of ETR, of the break and of OCREF clear. TIMx_SR
//! shows whether a channel captured at a rising or a falling edge, in bits of
//! its own (see [`Generation::Rearranged`]).
//!
//! The internal triggers are those of the tables in sections 17.4.3 and 18.4.3
//! that the chip has. They have ITR4 and ITR5 as "ITR0 (TS=100)" and "ITR1
//! (TS=101)", which the field TS gives TI1F_ED and TI1FP1. The model takes them
//! as TS 01000 and 01001, as that field and Puya's HAL have ITR4 and ITR5.
// TODO: check on hardware which TS selects TIM16's and TIM17's OC1.
//!
//! Section 18.4.10 gives TIM3_CNT 32 bits, but section 18.2 and TIM3_ARR 16,
//! and so has Puya's header. The model takes 16.
// TODO: check on hardware.
//!
//! The voltage detector breaks TIM1, TIM16 and TIM17 through SYSCFG (see
//! [`crate::syscfg::f040`]). On TIM1 that sets SBIF, whatever BKE says, by
//! figure 17-41.
//!
//! Not modelled, and a fault:
//!
//! - The comparators and the ADC's watchdog as sources.
//! - TIM1's and TIM3's TRGO as the encoder's clock, MMS 1000.
//! - The phase shift of TIM1's centre-aligned PWM, PWM_PHS_EN in TIM1_AF1 with
//!   CCRx_H, and the choice of the crest or the trough for its update
//!   interrupt, INTR_SEL.
//! - The RTC's alarm and the failure of the LSE as TIM16's and TIM17's TI1. The
//!   manual does not say what signals these are.

use microsim_stm32::timer::{
    self, ARPE, BKCMPE, BKCMPP, BKINE, BKINP, CEN, CKD, Capabilities, ClearInput, ETRSEL,
    Generation, MMS_3, OCCS, SMS, SMS_3, TDE, TS, TiSource, Tisel, UDIS, URS, ois, reg,
};
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription, mco};

use super::register;

const COMPARATOR_TI: TiSource =
    TiSource::Unmodelled("a comparator as a timer's input (TIMx_TISEL TIxSEL)");
const COMPARATOR_ETR: TiSource =
    TiSource::Unmodelled("a comparator as the timer's ETR source (TIMx_AF1 ETRSEL)");
const WATCHDOG_ETR: TiSource =
    TiSource::Unmodelled("the ADC's analog watchdog as the timer's ETR source (TIMx_AF1 ETRSEL)");
const COMPARATOR_CLEAR: ClearInput = ClearInput::Unmodelled(
    "a comparator as the source of the timer's OCREF clear (TIMx_AF2 OCRSEL)",
);
/// OCRSEL in TIMx_AF2, the source of OCREF clear with OCCS clear.
const OCRSEL: u32 = 0b111 << 16;
/// The values of OCRSEL but COMP1 and COMP2.
const RESERVED_OCRSEL: (u32, u32, &str) =
    (reg::AF2, 0b110 << 16, "a reserved TIMx_AF2 OCRSEL value");
const ENCODER_CLOCK: (u32, u32, &str) =
    (reg::CR2, MMS_3, "a timer's encoder clock as its trigger output (TIMx_CR2 MMS)");
const CREST_OR_TROUGH: &str =
    "the choice of TIM1's update interrupt at the crest or the trough (TIM1_AF1 INTR_SEL)";
const PHASE_SHIFT: &str =
    "the phase shift of TIM1's centre-aligned PWM (TIM1_AF1 PWM_PHS_EN, TIM1_CCRx CCRx_H)";
/// CCRx_H in TIM1_CCR1 to TIM1_CCR3.
const CCR_H: u32 = 0xFFFF << 16;

/// COMP1 and COMP2, which every TIxSEL of TIM1 and TIM3 selects: sections
/// 17.4.22 and 18.4.17.
const COMPARATORS: &[(u32, TiSource)] = &[(0b0001, COMPARATOR_TI), (0b0010, COMPARATOR_TI)];

/// TIM1 (chapter 17).
pub const TIM1: Capabilities = Capabilities {
    channels: 6,
    // Section 17.4.9.
    negated: 4,
    // Section 17.4.2.
    cr2: super::TIM1.cr2 | ois(5) | ois(6) | MMS_3,
    // Section 17.4.3.
    smcr: 0xFFFF | TS | SMS_3,
    triggers: [None, None, Some("TIM3_TRGO"), None],
    further_triggers: &[Some("TIM16_CH1"), Some("TIM17_CH1")],
    external_trigger: false,
    clear_input: COMPARATOR_CLEAR,
    // Sections 17.4.7 and 17.4.8.
    ocm_3: true,
    retriggerable: true,
    // Section 17.4.5.
    shows_edges: true,
    system_flag: true,
    // Section 17.4.23.
    af1: Some(BKINE | BKCMPE | BKINP | BKCMPP | ETRSEL),
    af2: OCRSEL,
    etr_sources: &[(0b0001, COMPARATOR_ETR), (0b0010, COMPARATOR_ETR), (0b0101, WATCHDOG_ETR)],
    break_comparators: BKCMPE,
    tisel: Tisel::Sources(&[COMPARATORS; 4]),
    generation: Generation::Rearranged,
    unmodelled: &[
        ENCODER_CLOCK,
        RESERVED_OCRSEL,
        (reg::AF1, 0b11 << 18, CREST_OR_TROUGH),
        (reg::AF1, 1 << 20, PHASE_SHIFT),
        (reg::CCR1, CCR_H, PHASE_SHIFT),
        (reg::CCR2, CCR_H, PHASE_SHIFT),
        (reg::CCR3, CCR_H, PHASE_SHIFT),
    ],
    ..super::TIM1
};

/// TIM3 (chapter 18).
pub const TIM3: Capabilities = Capabilities {
    // Section 18.4.2.
    cr2: super::TIM3.cr2 | MMS_3,
    // Section 18.4.3: SMS has three bits, though its text has one of five.
    smcr: 0xFF00 | SMS | OCCS | TS | timer::MSM,
    triggers: [Some("TIM1_TRGO"), None, None, Some("TIM14_CH1")],
    further_triggers: &[Some("TIM16_CH1"), Some("TIM17_CH1")],
    clear_input: COMPARATOR_CLEAR,
    // Section 10.1.3: the DMA request TIM3_TRG.
    event_requests: &[("TRGI", TDE)],
    // Section 18.4.5.
    shows_edges: true,
    // Section 18.4.18.
    af1: Some(ETRSEL),
    af2: OCRSEL,
    etr_sources: &[(0b0001, COMPARATOR_ETR), (0b0010, COMPARATOR_ETR), (0b0110, WATCHDOG_ETR)],
    tisel: Tisel::Sources(&[COMPARATORS; 4]),
    generation: Generation::Rearranged,
    unmodelled: &[ENCODER_CLOCK, RESERVED_OCRSEL],
    ..super::TIM3
};

/// TIM14 (chapter 19).
pub const TIM14: Capabilities = Capabilities {
    // Section 19.4.3.
    shows_edges: true,
    ti1_rmp: &[],
    // Section 19.4.11.
    tisel: Tisel::Sources(&[&[
        (0b0001, TiSource::Signal(mco::RTCCLK)),
        (0b0010, TiSource::Signal(mco::HSE_32)),
        (0b0011, TiSource::Signal(mco::MCO)),
    ]]),
    // Puya's HAL reads TIMx_SMCR on the timers alone that have it.
    null_smcr: false,
    generation: Generation::Rearranged,
    ..super::TIM14
};

/// TIM16 and TIM17 (chapter 20).
pub const TIM16: Capabilities = Capabilities {
    // Section 20.3.1.
    cr1: CEN | UDIS | URS | ARPE | CKD,
    // Section 20.3.4.
    shows_edges: true,
    // Section 20.3.15.
    af1: Some(BKINE | BKCMPE | BKINP | BKCMPP),
    break_comparators: BKCMPE,
    // Section 20.3.14.
    tisel: Tisel::Sources(&[&[
        (0b0010, TiSource::Signal(mco::MCO)),
        (0b0011, TiSource::Signal(mco::HSE_32)),
        (0b0100, TiSource::Unmodelled("the RTC's alarm as the timer's TI1 (TIMx_TISEL TI1SEL)")),
        (
            0b0101,
            TiSource::Unmodelled("the failure of the LSE as the timer's TI1 (TIMx_TISEL TI1SEL)"),
        ),
        (0b0110, TiSource::Signal(mco::LSI)),
    ]]),
    null_smcr: false,
    generation: Generation::Rearranged,
    ..super::TIM16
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
    register("CCR5", 0x48, 0),
    register("CCR6", 0x4C, 0),
    register("CCMR3", 0x50, 0),
    register("TISEL", 0x5C, 0),
    register("AF1", 0x60, 1),
    register("AF2", 0x64, 0),
    register("DCR", 0x3DC, 0),
    register("DMAR", 0x3E0, 0),
];

/// The registers of TIM3, with the reset values of section 18.4.
pub const TIM3_REGISTERS: &[ModelledRegister] = &[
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
    register("CCR1", 0x34, 0),
    register("CCR2", 0x38, 0),
    register("CCR3", 0x3C, 0),
    register("CCR4", 0x40, 0),
    register("TISEL", 0x5C, 0),
    register("AF1", 0x60, 0),
    register("AF2", 0x64, 0),
    register("DCR", 0x3DC, 0),
    register("DMAR", 0x3E0, 0),
];

/// The registers of TIM14, with the reset values of section 19.4.
pub const TIM14_REGISTERS: &[ModelledRegister] = &[
    register("CR1", 0x00, 0),
    register("DIER", 0x0C, 0),
    register("SR", 0x10, 0),
    register("EGR", 0x14, 0),
    register("CCMR1", 0x18, 0),
    register("CCER", 0x20, 0),
    register("CNT", 0x24, 0),
    register("PSC", 0x28, 0),
    register("ARR", 0x2C, 0xFFFF),
    register("CCR1", 0x34, 0),
    register("TISEL", 0x5C, 0),
];

/// The registers of TIM16 and TIM17, with the reset values of section 20.3.
pub const TIM16_REGISTERS: &[ModelledRegister] = &[
    register("CR1", 0x00, 0),
    register("CR2", 0x04, 0),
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
    register("BDTR", 0x44, 0),
    register("TISEL", 0x5C, 0),
    register("AF1", 0x60, 1),
    register("DCR", 0x3DC, 0),
    register("DMAR", 0x3E0, 0),
];

/// Add TIM1.
pub fn tim1_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM1, description, cx);
}

/// Add TIM3.
pub fn tim3_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM3, description, cx);
}

/// Add TIM14.
pub fn tim14_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM14, description, cx);
}

/// Add TIM16 or TIM17.
pub fn tim16_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM16, description, cx);
}
