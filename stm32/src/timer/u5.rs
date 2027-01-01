//! The STM32U5's timers, from RM0456 rev 7.
//!
//! They are of ST's second [`Generation`]: the G0's with more on top, of which
//! the internal triggers from ITR4 on are modelled. The rest is refused by
//! name: the encoders' index input and the combined gated and reset mode.
//! ES0587 rev 6 has no erratum of the timers.

use super::*;
use crate::adc::adc1;
use crate::adc::adc4::AWD;
use crate::comp::{COMP1, COMP2};
use crate::mco::{HSI_256, HSI16, MSI_4, MSI_1024, MSIK, MSIS};
use crate::mdf;
use crate::rtc::WAKE_UP;

/// The DMA requests of the trigger and the commutation event, which are one on
/// the G0.
const EVENT_REQUESTS: &[(&str, u32)] = &[("TRGI", TDE), ("COM", COMDE)];

/// TIM6 and TIM7, the basic timers (chapter 57): the G0's, with the additions
/// of the generation.
pub const TIM6: Capabilities = Capabilities {
    misses_matches: false,
    generation: Generation::Second,
    // Sections 57.4.1 and 57.4.8.
    without_clock: true,
    ..g0::TIM6
};

/// All but the pulse generator in TIMx_ECR.
const INDEX_INPUT: (u32, u32, &str) = (reg::ECR, 0xFF, "a timer's index input (TIMx_ECR)");
const INDEX_INTERRUPTS: &str = "a timer's index or index error interrupt (TIMx_DIER)";
const INDEX_PRELOAD: &str =
    "the preload of a timer's slave mode until an index event (TIMx_SMCR SMSPS)";
/// The sources of OCREF clear: tables 544, 566 and 583.
const COMPARATORS: ClearInput = ClearInput::Selected(&[COMP1, COMP2]);

/// The comparators as sources of a TIx: tables 534, 559, 560 and 562.
const BOTH: &[(u32, TiSource)] =
    &[(0b0001, TiSource::Signal(COMP1)), (0b0010, TiSource::Signal(COMP2))];

const MSIK_ETR: (u32, TiSource) = (0b0011, TiSource::Signal(MSIK));
const HSI_ETR: (u32, TiSource) = (0b0100, TiSource::Signal(HSI16));
const MSIS_ETR: (u32, TiSource) = (0b0101, TiSource::Signal(MSIS));

/// TIM2 (chapter 55): the G0's, with the additions of the generation.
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
    clear_input: COMPARATORS,
    // Sections 55.5.2 to 55.5.4.
    cr2: g0::TIM2.cr2 | MMS_3,
    smcr: g0::TIM2.smcr | SMSPE,
    dier: g0::TIM2.dier | DIRF | TERRF,
    // Table 564.
    etr_sources: &[
        (0b0001, TiSource::Signal(COMP1)),
        (0b0010, TiSource::Signal(COMP2)),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, TiSource::Signal("TIM3_ETR")),
        (0b1001, TiSource::Signal("TIM4_ETR")),
        (0b1010, TiSource::Signal("TIM5_ETR")),
        (0b1011, TiSource::Signal(LSE)),
    ],
    or1: false,
    burst: true,
    // Tables 559 to 562.
    tisel: Tisel::Sources(&[BOTH, BOTH, &[], BOTH]),
    misses_matches: false,
    core_dmar: false,
    generation: Generation::Second,
    // Sections 55.5.1 to 55.5.4, 55.5.21, 55.5.24 and 55.5.25.
    unmodelled: &[
        (reg::SMCR, SMSPS, INDEX_PRELOAD),
        (reg::DIER, 0b101 << 20, INDEX_INTERRUPTS),
        INDEX_INPUT,
    ],
    without_clock: true,
    // Section 55.5.25.
    af2: OCRSEL,
    ..g0::TIM2
};

/// TIM2 of a chip with the OTG_FS, whose SOF is ITR11.
pub const TIM2_WITH_OTG_FS: Capabilities = Capabilities {
    further_triggers: &[
        Some("TIM5_TRGO"),
        Some("TIM8_TRGO"),
        Some("TIM15_TRGO"),
        Some("TIM16_CH1"),
        Some("TIM17_CH1"),
        None,
        None,
        Some("OTG_FS_SOF"),
    ],
    ..TIM2
};

/// TIM3 (chapter 55): TIM2 but for its sources. Its counter is 32 bits too
/// (table 556).
pub const TIM3: Capabilities = Capabilities {
    triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), None, Some("TIM4_TRGO")],
    etr_sources: &[
        (0b0001, TiSource::Signal(COMP1)),
        (0b0010, TiSource::Signal(COMP2)),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, TiSource::Signal("TIM2_ETR")),
        (0b1001, TiSource::Signal("TIM4_ETR")),
        (0b1011, TiSource::Signal(adc1::AWD[0])),
        (0b1100, TiSource::Signal(adc1::AWD[1])),
        (0b1101, TiSource::Signal(adc1::AWD[2])),
    ],
    tisel: Tisel::Sources(&[BOTH, BOTH, &[], &[]]),
    ..TIM2
};

/// TIM4 (chapter 55): TIM2 but for its sources.
pub const TIM4: Capabilities = Capabilities {
    triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), Some("TIM3_TRGO"), None],
    etr_sources: &[
        (0b0001, TiSource::Signal(COMP1)),
        (0b0010, TiSource::Signal(COMP2)),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, TiSource::Signal("TIM3_ETR")),
        (0b1001, TiSource::Signal("TIM5_ETR")),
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
    // Table 564.
    etr_sources: &[
        (0b0001, TiSource::Signal(COMP1)),
        (0b0010, TiSource::Signal(COMP2)),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, TiSource::Signal("TIM2_ETR")),
        (0b1001, TiSource::Signal("TIM3_ETR")),
    ],
    // Table 559.
    tisel: Tisel::Sources(&[
        &[
            (0b0001, TiSource::Signal(LSI)),
            (0b0010, TiSource::Signal(LSE)),
            (0b0011, TiSource::Signal(WAKE_UP)),
            (0b0100, TiSource::Signal(COMP1)),
            (0b0101, TiSource::Signal(COMP2)),
        ],
        BOTH,
        &[],
        &[],
    ]),
    ..TIM4
};

/// The registers of TIM2 to TIM5, with the reset values of section 55.5.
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
    ModelledRegister { name: "DMAR", offset: 0x3E0, reset: Some(0) },
];

/// The [`BREAK_SOURCES`] but the comparators'.
const OTHER_BREAKS: u32 = BREAK_SOURCES & !(0b11 * BKCMP1E);
/// The bit of MDF1, and those that are left on TIM1 and TIM8: tables 541 and
/// 542.
const BKCMP7E: u32 = BKCMP1E << 6;
const OTHER_BREAKS_1: u32 = OTHER_BREAKS & !BKCMP7E;
const BREAK_SOURCE: &str = "a timer break input other than its pin and the comparators (BKCMP3E \
                            to BKCMP8E, BK2CMP3E to BK2CMP8E)";
const MORE_BREAKS: &str = "a timer break input other than its pin, the comparators and MDF1 \
                           (BKCMP3E to BKCMP6E, BKCMP8E, BK2CMP3E to BK2CMP6E, BK2CMP8E)";
/// The bits of TIMx_AF1 that set the polarity of the comparators.
const BREAK_POLARITIES: u32 = 0xF << 10;

/// TIM15 (section 56.7): the G0's, with the additions of the generation.
pub const TIM15: Capabilities = Capabilities {
    // Table 580.
    triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM4_TRGO")],
    further_triggers: &[
        Some("TIM5_TRGO"),
        Some("TIM8_TRGO"),
        None,
        Some("TIM16_CH1"),
        Some("TIM17_CH1"),
    ],
    // Section 56.7.8.
    ocref_clear: true,
    clear_input: COMPARATORS,
    // Section 56.7.3.
    smcr: g0::TIM15.smcr | SMSPE,
    // Section 56.7.4: there is no CC2DE.
    dier: UIE | ccie(1) | ccie(2) | COMIE | TIE | BIE | UDE | ccde(1) | COMDE | TDE,
    // Table 137 of chapter 17 has a request for each event.
    event_requests: EVENT_REQUESTS,
    burst: true,
    // Section 56.7.19.
    af1: Some(BKINE | BKINP | BREAK_SOURCES | BREAK_POLARITIES),
    // Table 582: the clock security system.
    internal_break: true,
    break_comparators: 0,
    break_signals: &[COMP1, COMP2],
    // Tables 578 and 579.
    tisel: Tisel::Sources(&[
        &[
            (0b0001, TiSource::Signal(LSE)),
            (0b0010, TiSource::Signal(COMP1)),
            (0b0011, TiSource::Signal(COMP2)),
        ],
        &[(0b0001, TiSource::Signal(COMP2))],
    ]),
    misses_matches: false,
    misses_breaks: false,
    generation: Generation::Second,
    // Sections 56.7.1, 56.7.3, 56.7.11 and 56.7.13 to 56.7.21.
    unmodelled: &[(reg::AF1, OTHER_BREAKS, BREAK_SOURCE)],
    af2: OCRSEL,
    without_clock: true,
    ..g0::TIM15
};

/// TIM16 and TIM17 (section 56.8): the G0's TIM16, with the additions of the
/// generation.
pub const TIM16: Capabilities = Capabilities {
    // Section 56.8.7.
    ocref_clear: true,
    clear_input: COMPARATORS,
    burst: true,
    // Section 56.8.17.
    af1: Some(BKINE | BKINP | BREAK_SOURCES | BREAK_POLARITIES),
    // Table 582: the clock security system.
    internal_break: true,
    break_comparators: 0,
    break_signals: &[COMP1, COMP2],
    or1: true,
    // Table 578.
    tisel: Tisel::Sources(&[&[
        (0b0010, TiSource::Signal(MCO)),
        (HSE_32_TISEL, TiSource::Signal(HSE_32)),
        (HSE_32_OFF, TiSource::Signal("RCC_HSE_32_OFF")),
        (0b0100, TiSource::Signal(WAKE_UP)),
        (0b0101, TiSource::Signal(LSE)),
        (0b0110, TiSource::Signal(LSI)),
        (0b0111, TiSource::Signal(MSI_1024)),
        (0b1000, TiSource::Signal(MSI_4)),
        (0b1001, TiSource::Signal(HSI_256)),
    ]]),
    misses_matches: false,
    misses_breaks: false,
    generation: Generation::Second,
    // Sections 56.8.1, 56.8.11, 56.8.13 and 56.8.15 to 56.8.20.
    unmodelled: &[(reg::AF1, OTHER_BREAKS, BREAK_SOURCE)],
    af2: OCRSEL,
    without_clock: true,
    ..g0::TIM16
};

/// The registers of TIM15, with the reset values of section 56.7.
pub const TIM15_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SMCR", offset: reg::SMCR, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "RCR", offset: reg::RCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "BDTR", offset: reg::BDTR, reset: Some(0) },
    ModelledRegister { name: "DTR2", offset: 0x54, reset: Some(0) },
    ModelledRegister { name: "TISEL", offset: 0x5C, reset: Some(0) },
    ModelledRegister { name: "AF1", offset: reg::AF1, reset: Some(BKINE) },
    ModelledRegister { name: "AF2", offset: reg::AF2, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: 0x3DC, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: 0x3E0, reset: Some(0) },
];

/// The registers of TIM16 and TIM17, with the reset values of section 56.8, as
/// [`TIM15_REGISTERS`].
pub const TIM16_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "DIER", offset: reg::DIER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "EGR", offset: reg::EGR, reset: Some(0) },
    ModelledRegister { name: "CCMR1", offset: reg::CCMR1, reset: Some(0) },
    ModelledRegister { name: "CCER", offset: reg::CCER, reset: Some(0) },
    ModelledRegister { name: "CNT", offset: reg::CNT, reset: Some(0) },
    ModelledRegister { name: "PSC", offset: reg::PSC, reset: Some(0) },
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "RCR", offset: reg::RCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "BDTR", offset: reg::BDTR, reset: Some(0) },
    ModelledRegister { name: "DTR2", offset: 0x54, reset: Some(0) },
    ModelledRegister { name: "TISEL", offset: 0x5C, reset: Some(0) },
    ModelledRegister { name: "AF1", offset: reg::AF1, reset: Some(BKINE) },
    ModelledRegister { name: "AF2", offset: reg::AF2, reset: Some(0) },
    ModelledRegister { name: "OR1", offset: 0x68, reset: Some(0) },
    ModelledRegister { name: "DCR", offset: 0x3DC, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: 0x3E0, reset: Some(0) },
];

/// TIM1 (section 54.6): the G0's, with a complementary output on its fourth
/// channel and the additions of the generation.
pub const TIM1: Capabilities = Capabilities {
    // Section 54.6.11: CC4NE.
    complementary: 4,
    // Table 538.
    triggers: [None, Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM4_TRGO")],
    further_triggers: &[
        Some("TIM5_TRGO"),
        Some("TIM8_TRGO"),
        Some("TIM15_TRGO"),
        Some("TIM16_CH1"),
        Some("TIM17_CH1"),
    ],
    clear_input: COMPARATORS,
    // Section 54.6.2.
    cr2: c0::TIM1.cr2 | oisn(4) | MMS_3,
    // Sections 54.6.3 and 54.6.4.
    smcr: g0::TIM1.smcr | SMSPE,
    dier: g0::TIM1.dier | DIRF | TERRF,
    // Table 137 of chapter 17 has a request for each event.
    event_requests: EVENT_REQUESTS,
    burst: true,
    // Sections 54.6.27 and 54.6.28.
    af1: Some(BKINE | BKINP | BREAK_SOURCES | BREAK_POLARITIES | ETRSEL),
    af2: BK2INE | BK2INP | BREAK_SOURCES | BREAK_POLARITIES | OCRSEL,
    // Table 539.
    etr_sources: &[
        (0b0001, TiSource::Signal(COMP1)),
        (0b0010, TiSource::Signal(COMP2)),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, TiSource::Signal(adc1::AWD[0])),
        (0b1001, TiSource::Signal(adc1::AWD[1])),
        (0b1010, TiSource::Signal(adc1::AWD[2])),
        (0b1011, TiSource::Signal(AWD[0])),
        (0b1100, TiSource::Signal(AWD[1])),
        (0b1101, TiSource::Signal(AWD[2])),
    ],
    // Table 543: the clock security system.
    internal_break: true,
    system_flag: true,
    break_comparators: 0,
    break_signals: &[COMP1, COMP2],
    modulator_breaks: Some([mdf::BREAKS[0], mdf::BREAKS[1]]),
    or1: false,
    // Tables 534 to 537.
    tisel: Tisel::Sources(&[BOTH, &[], &[], &[]]),
    misses_matches: false,
    misses_breaks: false,
    core_dmar: false,
    interrupts: 4,
    generation: Generation::Second,
    // Sections 54.6.1 to 54.6.4, 54.6.14, 54.6.16 to 54.6.19, 54.6.21,
    // 54.6.22, 54.6.24, 54.6.25 and 54.6.27 to 54.6.29.
    unmodelled: &[
        (reg::SMCR, SMSPS, INDEX_PRELOAD),
        (reg::DIER, 0b101 << 20, INDEX_INTERRUPTS),
        INDEX_INPUT,
        (reg::AF1, OTHER_BREAKS_1, MORE_BREAKS),
        (reg::AF2, OTHER_BREAKS_1, MORE_BREAKS),
    ],
    without_clock: true,
    ..g0::TIM1
};

/// TIM8 (section 54.6): TIM1 but for its triggers.
pub const TIM8: Capabilities = Capabilities {
    triggers: [Some("TIM1_TRGO"), Some("TIM2_TRGO"), Some("TIM3_TRGO"), Some("TIM4_TRGO")],
    further_triggers: &[
        Some("TIM5_TRGO"),
        None,
        Some("TIM15_TRGO"),
        Some("TIM16_CH1"),
        Some("TIM17_CH1"),
    ],
    modulator_breaks: Some([mdf::BREAKS[2], mdf::BREAKS[3]]),
    ..TIM1
};

/// The registers of TIM1 and TIM8, with the reset values of section 54.6, as
/// [`TIM2_REGISTERS`].
pub const TIM1_REGISTERS: &[ModelledRegister] = &[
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
    ModelledRegister { name: "ARR", offset: reg::ARR, reset: Some(0xFFFF) },
    ModelledRegister { name: "RCR", offset: reg::RCR, reset: Some(0) },
    ModelledRegister { name: "CCR1", offset: reg::CCR1, reset: Some(0) },
    ModelledRegister { name: "CCR2", offset: reg::CCR2, reset: Some(0) },
    ModelledRegister { name: "CCR3", offset: reg::CCR3, reset: Some(0) },
    ModelledRegister { name: "CCR4", offset: reg::CCR4, reset: Some(0) },
    ModelledRegister { name: "BDTR", offset: reg::BDTR, reset: Some(0) },
    ModelledRegister { name: "CCR5", offset: 0x48, reset: Some(0) },
    ModelledRegister { name: "CCR6", offset: 0x4C, reset: Some(0) },
    ModelledRegister { name: "CCMR3", offset: 0x50, reset: Some(0) },
    ModelledRegister { name: "DTR2", offset: 0x54, reset: Some(0) },
    ModelledRegister { name: "ECR", offset: 0x58, reset: Some(0) },
    ModelledRegister { name: "TISEL", offset: 0x5C, reset: Some(0) },
    ModelledRegister { name: "AF1", offset: reg::AF1, reset: Some(BKINE) },
    ModelledRegister { name: "AF2", offset: reg::AF2, reset: Some(BK2INE) },
    ModelledRegister { name: "DCR", offset: 0x3DC, reset: Some(0) },
    ModelledRegister { name: "DMAR", offset: 0x3E0, reset: Some(0) },
];

/// The signals of TIM1 and TIM8, as [`TIM1_SIGNALS`](super::TIM1_SIGNALS), with
/// the complementary output of the fourth channel.
pub const TIM1_SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("CH3", Direction::Both),
    ("CH4", Direction::Both),
    ("CH1N", Direction::Out),
    ("CH2N", Direction::Out),
    ("CH3N", Direction::Out),
    ("CH4N", Direction::Out),
    ("BKIN", Direction::Both),
    ("BKIN2", Direction::Both),
    ("ETR", Direction::In),
];

/// What DCMI_VSYNC and DCMI_HSYNC are as sources of ETR on the STM32U595.
const VSYNC_ETR: (u32, TiSource) = (0b0110, TiSource::Signal("DCMI_VSYNC"));
const HSYNC_ETR: (u32, TiSource) = (0b1110, TiSource::Signal("DCMI_HSYNC"));

/// TIM1 of the STM32U595 and STM32U5A5, with the sources of ETR of table 540.
pub const TIM1_U595: Capabilities = Capabilities {
    etr_sources: &[
        (0b0001, TiSource::Signal(COMP1)),
        (0b0010, TiSource::Signal(COMP2)),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, TiSource::Signal(adc1::AWD[0])),
        (0b1001, TiSource::Signal(adc1::AWD[1])),
        (0b1010, TiSource::Signal(adc1::AWD[2])),
        (0b1011, TiSource::Signal(AWD[0])),
        (0b1100, TiSource::Signal(AWD[1])),
        (0b1101, TiSource::Signal(AWD[2])),
        (0b0110, TiSource::Signal(adc1::AWD_ADC2[1])),
        (0b0111, TiSource::Signal(adc1::AWD_ADC2[2])),
        (0b1110, TiSource::Signal(adc1::AWD_ADC2[0])),
    ],
    ..TIM1
};

/// TIM8 of the STM32U595 and STM32U5A5, with the sources of ETR of table 540.
pub const TIM8_U595: Capabilities = Capabilities {
    etr_sources: &[
        (0b0001, TiSource::Signal(COMP1)),
        (0b0010, TiSource::Signal(COMP2)),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, TiSource::Signal(adc1::AWD[0])),
        (0b1001, TiSource::Signal(adc1::AWD[1])),
        (0b1010, TiSource::Signal(adc1::AWD[2])),
        (0b1011, TiSource::Signal(AWD[0])),
        (0b1100, TiSource::Signal(AWD[1])),
        (0b1101, TiSource::Signal(AWD[2])),
        (0b0110, TiSource::Signal(adc1::AWD_ADC2[1])),
        (0b0111, TiSource::Signal(adc1::AWD_ADC2[2])),
        (0b1110, TiSource::Signal(adc1::AWD_ADC2[0])),
    ],
    ..TIM8
};

/// TIM2 of the STM32U595 and STM32U5A5, with the sources of ETR of table 565,
/// and with the SOF of the OTG_HS as ITR11.
pub const TIM2_U595: Capabilities = Capabilities {
    etr_sources: &[
        (0b0001, TiSource::Signal(COMP1)),
        (0b0010, TiSource::Signal(COMP2)),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, TiSource::Signal("TIM3_ETR")),
        (0b1001, TiSource::Signal("TIM4_ETR")),
        (0b1010, TiSource::Signal("TIM5_ETR")),
        (0b1011, TiSource::Signal(LSE)),
        VSYNC_ETR,
        HSYNC_ETR,
    ],
    further_triggers: &[
        Some("TIM5_TRGO"),
        Some("TIM8_TRGO"),
        Some("TIM15_TRGO"),
        Some("TIM16_CH1"),
        Some("TIM17_CH1"),
        None,
        None,
        Some("OTG_HS_SOF"),
    ],
    ..TIM2
};

/// TIM3 of the STM32U595 and STM32U5A5, with the sources of ETR of table 565.
pub const TIM3_U595: Capabilities = Capabilities {
    etr_sources: &[
        (0b0001, TiSource::Signal(COMP1)),
        (0b0010, TiSource::Signal(COMP2)),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, TiSource::Signal("TIM2_ETR")),
        (0b1001, TiSource::Signal("TIM4_ETR")),
        (0b1011, TiSource::Signal(adc1::AWD[0])),
        (0b1100, TiSource::Signal(adc1::AWD[1])),
        (0b1101, TiSource::Signal(adc1::AWD[2])),
        VSYNC_ETR,
        HSYNC_ETR,
    ],
    ..TIM3
};

/// TIM4 of the STM32U595 and STM32U5A5, with the sources of ETR of table 565.
pub const TIM4_U595: Capabilities = Capabilities {
    etr_sources: &[
        (0b0001, TiSource::Signal(COMP1)),
        (0b0010, TiSource::Signal(COMP2)),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, TiSource::Signal("TIM3_ETR")),
        (0b1001, TiSource::Signal("TIM5_ETR")),
        (0b1011, TiSource::Signal(adc1::AWD_ADC2[0])),
        (0b1100, TiSource::Signal(adc1::AWD_ADC2[1])),
        (0b1101, TiSource::Signal(adc1::AWD_ADC2[2])),
        VSYNC_ETR,
        HSYNC_ETR,
    ],
    ..TIM4
};

/// TIM5 of the STM32U595 and STM32U5A5, with the sources of ETR of table 565.
pub const TIM5_U595: Capabilities = Capabilities {
    etr_sources: &[
        (0b0001, TiSource::Signal(COMP1)),
        (0b0010, TiSource::Signal(COMP2)),
        MSIK_ETR,
        HSI_ETR,
        MSIS_ETR,
        (0b1000, TiSource::Signal("TIM2_ETR")),
        (0b1001, TiSource::Signal("TIM3_ETR")),
        VSYNC_ETR,
        HSYNC_ETR,
    ],
    ..TIM5
};
