//! The STM32U5's timers, from RM0456 rev 7.
//!
//! They are of ST's second [`Generation`]: the G0's with more on top, of which
//! the internal triggers from ITR4 on are modelled. The rest is refused by
//! name: dithering, the encoder modes with their index input, the pulse on
//! compare, the asymmetric dead-time and DMA bursts, which select their source
//! with DBSS. ES0587 rev 6 has no erratum of the timers.

use super::*;

const DITHERING: &str = "a timer's dithering mode (TIMx_CR1 DITHEN)";

/// TIM6 and TIM7, the basic timers (chapter 57): the G0's with dithering.
pub const TIM6: Capabilities = Capabilities {
    misses_matches: false,
    generation: Generation::Second,
    // Sections 57.4.1 and 57.4.8.
    unmodelled: &[(reg::CR1, DITHEN, DITHERING), (reg::ARR, DITHERED, DITHERED_ARR)],
    ..g0::TIM6
};

const BURST: &str = "a timer's DMA bursts, which DBSS starts (TIMx_DCR)";
const ENCODER_SETTINGS: &str = "a timer's index input or pulse generator (TIMx_ECR)";
const ENCODER_INTERRUPTS: &str =
    "a timer's index, direction change or transition error interrupt (TIMx_DIER)";
const SMS_PRELOAD: &str = "the preload of a timer's slave mode (TIMx_SMCR SMSPE)";
const ENCODER_CLOCK: &str = "a timer's encoder clock as its trigger output (TIMx_CR2 MMS)";
const CLEAR_SELECTION: &str =
    "a source of the timer's OCREF clear other than COMP1 (TIMx_AF2 OCRSEL)";
const DITHERED_ARR: &str = "bits 19:16 of TIMx_ARR, which a timer uses for dithering alone";

/// The input of OCREF clear with OCCS clear, or without OCCS: the comparator
/// that OCRSEL in TIMx_AF2 selects, which has no model.
const COMPARATOR: ClearInput =
    ClearInput::Unmodelled("COMP1 as the source of the timer's OCREF clear (TIMx_AF2 OCRSEL)");

/// The bits of ARR and CCRx that only dithering uses.
const DITHERED: u32 = 0xF << 16;

const MSIK_ETR: Source = (0b0011, "the MSIK as the timer's ETR source (TIMx_AF1 ETRSEL)");
const HSI_ETR: Source = (0b0100, "the HSI16 as the timer's ETR source (TIMx_AF1 ETRSEL)");
const MSIS_ETR: Source = (0b0101, "the MSIS as the timer's ETR source (TIMx_AF1 ETRSEL)");
const OTHER_ETR: &str = "the ETR pin of another timer as the timer's ETR source (TIMx_AF1 ETRSEL)";

const COMP1_ANY: TiSource =
    TiSource::Unmodelled("COMP1 as an input of the timer (TIMx_TISEL TIxSEL)");
const CLOCK_TI1: TiSource =
    TiSource::Unmodelled("a clock as the timer's TI1 input (TIMx_TISEL TI1SEL)");
const WAKE_UP_TI1: TiSource =
    TiSource::Unmodelled("the RTC's wake-up as the timer's TI1 input (TIMx_TISEL TI1SEL)");

/// TIM2 (chapter 55): the G0's, with the additions of the generation.
///
/// Its TS also selects ITR11, the SOF of a USB that the STM32U545 does not have
/// (table 563).
pub const TIM2: Capabilities = Capabilities {
    // Table 563.
    triggers: [Some("TIM1_TRGO"), None, Some("TIM3_TRGO"), Some("TIM4_TRGO")],
    further_triggers: &[
        Some("TIM5_TRGO"),
        Some("TIM8_TRGO"),
        Some("TIM15_TRGO"),
        Some("TIM16_CH1"),
        Some("TIM17_CH1"),
    ],
    clear_input: COMPARATOR,
    // Table 564.
    etr_sources: &[
        (0b0001, COMP1_ETR),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, OTHER_ETR),
        (0b1001, OTHER_ETR),
        (0b1010, OTHER_ETR),
        (0b1011, "the LSE as the timer's ETR source (TIMx_AF1 ETRSEL)"),
    ],
    or1: false,
    burst: false,
    // Tables 559 to 562.
    tisel: Tisel::Sources(&[
        &[(0b0001, COMP1_ANY)],
        &[(0b0001, COMP1_ANY)],
        &[],
        &[(0b0001, COMP1_ANY)],
    ]),
    misses_matches: false,
    core_dmar: false,
    generation: Generation::Second,
    // Sections 55.5.1 to 55.5.4, 55.5.21, 55.5.24 and 55.5.25.
    unmodelled: &[
        (reg::CR1, DITHEN, DITHERING),
        (reg::CR2, 1 << 25, ENCODER_CLOCK),
        (reg::SMCR, 0b11 << 24, SMS_PRELOAD),
        (reg::DIER, 0xF << 20, ENCODER_INTERRUPTS),
        (reg::ECR, u32::MAX, ENCODER_SETTINGS),
        (reg::AF2, u32::MAX, CLEAR_SELECTION),
        (reg::DCR, u32::MAX, BURST),
    ],
    ..g0::TIM2
};

/// TIM3 (chapter 55): TIM2 but for its sources. Its counter is 32 bits too
/// (table 556).
pub const TIM3: Capabilities = Capabilities {
    triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), None, Some("TIM4_TRGO")],
    etr_sources: &[
        (0b0001, COMP1_ETR),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, OTHER_ETR),
        (0b1001, OTHER_ETR),
        (0b1011, ADC_AWD),
        (0b1100, ADC_AWD),
        (0b1101, ADC_AWD),
    ],
    tisel: Tisel::Sources(&[&[(0b0001, COMP1_ANY)], &[(0b0001, COMP1_ANY)], &[], &[]]),
    ..TIM2
};

/// TIM4 (chapter 55): TIM2 but for its sources.
pub const TIM4: Capabilities = Capabilities {
    triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), Some("TIM3_TRGO"), None],
    etr_sources: &[
        (0b0001, COMP1_ETR),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, OTHER_ETR),
        (0b1001, OTHER_ETR),
    ],
    ..TIM3
};

/// TIM5 (chapter 55): TIM2 but for its sources.
pub const TIM5: Capabilities = Capabilities {
    triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM4_TRGO")],
    further_triggers: &[
        None,
        Some("TIM8_TRGO"),
        Some("TIM15_TRGO"),
        Some("TIM16_CH1"),
        Some("TIM17_CH1"),
    ],
    // Table 559: the LSI, the LSE, the RTC's wake-up and COMP1.
    tisel: Tisel::Sources(&[
        &[(0b0001, CLOCK_TI1), (0b0010, CLOCK_TI1), (0b0011, WAKE_UP_TI1), (0b0100, COMP1_ANY)],
        &[(0b0001, COMP1_ANY)],
        &[],
        &[],
    ]),
    ..TIM4
};

/// The registers of TIM2 to TIM5, with the reset values of section 55.5.
/// TIMx_DMAR has no model, as the bursts have none.
pub const TIM2_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCMR2", offset: reg::CCMR2, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF_FFFF) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR3, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR4, reset: Some(0) },
    ModelledRegister { name: "ECR", offset: 0x58, reset: Some(0) },
    ModelledRegister { name: "TISEL", offset: 0x5C, reset: Some(0) },
    ModelledRegister { name: "AF1", offset: reg::AF1, reset: Some(0) },
    ModelledRegister { name: "AF2", offset: reg::AF2, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: 0x3DC, reset: Some(0) },
];
