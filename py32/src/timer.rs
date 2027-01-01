//! The timers TIM1, TIM3, TIM14, TIM16 and TIM17: PY32F030 Reference Manual
//! V1.6 chapters 17 to 20.
//!
//! They are the STM32C0's timers without what those have on top of older
//! ones, and share their model (see [`microsim_stm32::timer`], also for the
//! timing and for what is not modelled). They have no TIMx_AF1, TIMx_AF2 or
//! TIMx_TISEL, no UIFREMAP, and no OCxM or SMS values above 0111. TIM1 has four
//! channels and one break input. TIM3 has no ETR, TIM14 no one-pulse mode and
//! TIM16 and TIM17 no CCUS. TIM14_OR selects what TIM14's channel captures: its
//! pin, RTCCLK, HSE/32 or MCO.
//!
//! The timer clock is PCLK when the APB prescaler is 1, else twice PCLK (figure
//! 8-1).
//!
//! No document says what a register does with the clock off in RCC. The time
//! driver of the Rust crate py32-hal reads TIMx_CNT before it has enabled the
//! clock. A register that holds 0 can be read then. Any other access with the
//! clock off is a fault.
// TODO: measure on hardware: what the registers read with the clock off once
// they were written.
//!
//! The manual names no size of access. The model takes half-words and words, as
//! on the STM32C0, and refuses bytes. A half-word written lands in both halves
//! of the register's word: "An AHB halfword write operation of the data
//! "0xB1B0" to 0x0 (or to 0x2) will be converted to an APB word write operation
//! of the data "0xB1B0B1B0" to 0x0" (section 11.3.4). The manuals of the
//! PY32F002A, PY32F002B and PY32F002B-C, which have no DMA, do not say so. A
//! half-word write is a fault there if the other half of the register has bits.
// TODO: measure on hardware on the PY32F002B whether it does the same.
//!
//! TIM14, TIM16 and TIM17 have no TIMx_SMCR, but Puya's HAL reads it whenever
//! it starts a timer, and writes 0 to it. Its place reads as 0 and takes only
//! 0.
//!
//! TIM1, TIM16 and TIM17 have internal break sources besides BKIN, which
//! SYSCFG_CFGR2 selects (see [`crate::syscfg`]). BKE enables them too, and BKP
//! does not invert them, as figures 17-1 and 20-1 OR them in after it. SYSCFG
//! also selects the source of TIM1's ETR.
//!
//! The PY32F002B has TIM1 and TIM14 (PY32F002B Reference Manual V1.0 chapters
//! 15 and 16). TIMx_SR shows whether a channel captured at a rising or a
//! falling edge, in ICxIR and ICxIF. The model takes these as the edges of the
//! input, whatever CCxP says. TIM14 has the one-pulse mode, and its OC1 is
//! TIM1's ITR0.
//!
//! The PY32F002B-C has those flags too. Its TIM14 has no one-pulse mode, and
//! captures its pin or MCO alone (PY32F002B-C Reference Manual V1.0 sections
//! 16.4.1 and 16.4.11). SYSCFG selects the source of its TIM1's channel 1, and
//! whether a comparator clears OCxREF with OCCS clear.
//!
//! The PY32F040's timers are in [`f040`], the PY32F031's in [`f031`], the
//! PY32F032's in [`f032`] and the PY32L090's in [`l090`].
// TODO: check on hardware on the PY32F002B: that ICxIR and ICxIF are the edges
// before CCxP, that a capture by CCxG sets neither, as in the model, what one
// from TRC sets, which is a fault, and that ITR0 is TIM14's OC1. The manual
// says only "TIM14", which has no TRGO.
// TODO: measure on hardware: whether these timers miss the second of two
// matches at consecutive ticks, as the errata of the STM32C0 and G0 have it
// (the model: no, as no document of Puya's says so), what byte accesses do, and
// what the place of TIMx_SMCR reads on the timers without it.
// TODO: measure on hardware which input encoder modes 1 and 2 count, which are
// a fault until then: with SMS = 001 it is TI2 in the manual (sections 17.3.16
// and 17.4.3), and TI1 in Puya's HAL (TIM_ENCODERMODE_TI1).
// TODO: measure on hardware what TIMx_ARR at 0 does, which is a fault until
// then: "The counter is blocked while the auto-reload value is null" in section
// 18.4.12, but Puya's example TIM1_TIM3_Cascade has TIM3 divide by one that
// way, and its readme says that the LED blinks.
// TODO: measure on hardware until when OCREF clear holds OCxREF low: "until the
// next update event of UEV occurs" in section 17.3.13, but "until the next
// transition to the active state, on the following PWM cycle" in the STM32C0's
// RM0490 rev 6 section 17.3.18, which the model follows. The two differ
// centre-aligned, in PWM mode 2, and where UG or a trigger resets the counter.
// TODO: check on hardware what Puya's application note AN1065 V1.6 section 13
// says of TIM1: disabled and enabled again, OCREF of channels 1 to 3 is not
// cleared and that of channel 4 is, so that the channels lose their
// synchronisation. It does not say whether CEN, CCxE or MOE disables. The model
// keeps OCREF of all four.

use microsim_stm32::timer::{
    self, AOE, ARPE, BG, BIE, BKE, BKP, CCDS, CCPC, CEN, CKD, CMS, COMIE, Capabilities, ClearInput,
    DIR, DTG, LOCK, MMS, MOE, MSM, OCCS, OPM, OSSI, OSSR, SMS, TI1S, TiSource, Tisel, UDE, UDIS,
    UG, UIE, URS, c0, ccde, ccg, ccie, ois, oisn, reg,
};
use microsim_stm32::{
    Context, Description, Direction, ModelledRegister, PeripheralDescription, mco,
};

pub mod f031;
pub mod f032;
pub mod f040;
pub mod l090;

/// `TS[2:0]` in TIMx_SMCR.
const TS: u32 = 0b111 << 4;
/// The input of OCREF clear with OCCS clear. Section 17.4.3 calls it the
/// OCREF_CLR input, and no section says what drives it.
const CLEAR_INPUT: ClearInput = ClearInput::Unmodelled(
    "OCREF clear by the undocumented OCREF_CLR input (TIMx_SMCR OCCS clear)",
);
/// TIMx_BDTR, sections 17.4.18 and 20.3.13.
const BDTR: u32 = DTG | LOCK | OSSI | OSSR | BKE | BKP | AOE | MOE;

/// TIM1, the advanced-control timer (chapter 17): four channels, three of them
/// with a complementary output.
pub const TIM1: Capabilities = Capabilities {
    channels: 4,
    // Section 17.4.9: TIM1_CCER has no CC4NP.
    negated: 3,
    // Section 17.4.1.
    cr1: CEN | UDIS | URS | OPM | DIR | CMS | ARPE | CKD,
    // Section 17.4.3.
    smcr: 0xFFFF,
    // Sections 17.4.7 and 17.4.8: OCxM is three bits.
    retriggerable: false,
    combined: false,
    asymmetric: false,
    ocm_3: false,
    // Section 17.4.2.
    cr2: timer::CCUS
        | CCPC
        | CCDS
        | MMS
        | TI1S
        | ois(1)
        | oisn(1)
        | ois(2)
        | oisn(2)
        | ois(3)
        | oisn(3)
        | ois(4),
    // Section 17.4.6.
    egr: c0::TIM1.egr & !timer::B2G,
    // Section 17.4.13.
    rcr: 0xFF,
    bdtr: BDTR,
    break_inputs: 1,
    // Figure 17-1.
    internal_break: true,
    // Section 10.1.2: ETR_SRC_TIM1 in SYSCFG_CFGR2.
    external_trigger: true,
    af1: None,
    af2: 0,
    etr_sources: &[],
    tisel: Tisel::Absent,
    misses_matches: false,
    clear_input: CLEAR_INPUT,
    // Table 11-3: TIM1_COM and TIM1_TRIG are requests of their own.
    event_requests: &[("COM", timer::COMDE), ("TRGI", timer::TDE)],
    without_clock: true,
    ..c0::TIM1
};

/// The PY32F002A's TIM1: PY32F002A Reference Manual V1.4 table 14-2 has no
/// internal triggers.
pub const TIM1_F002A: Capabilities = Capabilities {
    triggers: [None; 4],
    // The manual, without a DMA, does not say.
    copies_halves: false,
    ..TIM1
};

/// The PY32F002B's TIM1: PY32F002B Reference Manual V1.0 sections 15.4.3 and
/// 15.4.5.
pub const TIM1_F002B: Capabilities = Capabilities {
    triggers: [Some("TIM14_CH1"), None, None, None],
    shows_edges: true,
    // The manual, without a DMA, does not say.
    copies_halves: false,
    ..TIM1
};

/// The PY32F002B-C's TIM1: PY32F002B-C Reference Manual V1.0 section 10.1.1 has
/// SYSCFG select what its channel 1 captures and what its OCREF_CLR input is.
pub const TIM1_F002B_C: Capabilities =
    Capabilities { selected_input: Some(1), clear_input: ClearInput::Signal, ..TIM1_F002B };

/// TIM3 (chapter 18): four channels, counting up, down or centre-aligned.
pub const TIM3: Capabilities = Capabilities {
    // Section 18.4.1.
    cr1: CEN | UDIS | URS | OPM | DIR | CMS | ARPE | CKD,
    // Section 18.4.3: no ETR settings.
    smcr: SMS | OCCS | TS | MSM,
    // Sections 18.4.7 and 18.4.8: OCxM is three bits.
    retriggerable: false,
    combined: false,
    asymmetric: false,
    ocm_3: false,
    af1: None,
    tisel: Tisel::Absent,
    misses_matches: false,
    clear_input: CLEAR_INPUT,
    without_clock: true,
    ..c0::TIM3
};

/// The sources of TIM14's TI1 that the PY32F002B has too.
const HSE_TI1: (u32, TiSource) = (0b10, TiSource::Signal(mco::HSE_32));
const MCO_TI1: (u32, TiSource) = (0b11, TiSource::Signal(mco::MCO));

/// TIM14 (chapter 19): one channel, counting up.
pub const TIM14: Capabilities = Capabilities {
    // Section 19.4.1.
    cr1: CEN | UDIS | URS | ARPE | CKD,
    null_smcr: true,
    // Section 19.4.11: TIM14_OR.
    ti1_rmp: &[(0b01, TiSource::Signal(mco::RTCCLK)), HSE_TI1, MCO_TI1],
    tisel: Tisel::Absent,
    misses_matches: false,
    bytes: false,
    without_clock: true,
    ocm_3: false,
    ..c0::TIM14
};

/// The PY32F002B's TIM14: PY32F002B Reference Manual V1.0 section 16.4.1 has
/// OPM, and section 16.4.11 reserves TI1_RMP 01.
pub const TIM14_F002B: Capabilities = Capabilities {
    cr1: CEN | UDIS | URS | OPM | ARPE | CKD,
    ti1_rmp: &[HSE_TI1, MCO_TI1],
    // Section 16.4.3.
    shows_edges: true,
    // As TIM1's.
    copies_halves: false,
    ..TIM14
};

/// The PY32F002B-C's TIM14: PY32F002B-C Reference Manual V1.0 section 16.4.1
/// has no OPM, and section 16.4.11 reserves TI1_RMP 01 and 10.
pub const TIM14_F002B_C: Capabilities =
    Capabilities { cr1: TIM14.cr1, ti1_rmp: &[MCO_TI1], ..TIM14_F002B };

/// The PY32F002A's TIM16.
pub const TIM16_F002A: Capabilities = Capabilities { copies_halves: false, ..TIM16 };

/// TIM16 and TIM17 (chapter 20): one channel with a complementary output,
/// counting up.
pub const TIM16: Capabilities = Capabilities {
    // Section 20.3.1.
    cr1: CEN | UDIS | URS | OPM | ARPE | CKD,
    null_smcr: true,
    // Section 20.3.2.
    cr2: CCPC | CCDS | ois(1) | oisn(1),
    // Section 20.3.3.
    dier: UIE | ccie(1) | COMIE | BIE | UDE | ccde(1),
    // Section 20.3.5.
    egr: UG | ccg(1) | timer::COMG | BG,
    bdtr: BDTR,
    // Figure 20-1.
    internal_break: true,
    af1: None,
    tisel: Tisel::Absent,
    misses_matches: false,
    without_clock: true,
    ocm_3: false,
    ..c0::TIM16
};

const fn register(name: &'static str, offset: u32, reset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(reset) }
}

/// The registers of TIM1, with the reset values of section 17.4.
pub const TIM1_REGISTERS: &[ModelledRegister] = &[
    register("CR1", reg::CR1, 0),
    register("CR2", reg::CR2, 0),
    register("SMCR", reg::SMCR, 0),
    register("DIER", reg::DIER, 0),
    register("SR", reg::SR, 0),
    register("EGR", reg::EGR, 0),
    register("CCMR1", reg::CCMR1, 0),
    register("CCMR2", reg::CCMR2, 0),
    register("CCER", reg::CCER, 0),
    register("CNT", reg::CNT, 0),
    register("PSC", reg::PSC, 0),
    register("ARR", reg::ARR, 0xFFFF),
    register("RCR", reg::RCR, 0),
    register("CCR1", reg::CCR1, 0),
    register("CCR2", reg::CCR2, 0),
    register("CCR3", reg::CCR3, 0),
    register("CCR4", reg::CCR4, 0),
    register("BDTR", reg::BDTR, 0),
    register("DCR", reg::DCR, 0),
    register("DMAR", reg::DMAR, 0),
];

/// The registers of TIM3, with the reset values of section 18.4.
pub const TIM3_REGISTERS: &[ModelledRegister] = &[
    register("CR1", reg::CR1, 0),
    register("CR2", reg::CR2, 0),
    register("SMCR", reg::SMCR, 0),
    register("DIER", reg::DIER, 0),
    register("SR", reg::SR, 0),
    register("EGR", reg::EGR, 0),
    register("CCMR1", reg::CCMR1, 0),
    register("CCMR2", reg::CCMR2, 0),
    register("CCER", reg::CCER, 0),
    register("CNT", reg::CNT, 0),
    register("PSC", reg::PSC, 0),
    register("ARR", reg::ARR, 0xFFFF),
    register("CCR1", reg::CCR1, 0),
    register("CCR2", reg::CCR2, 0),
    register("CCR3", reg::CCR3, 0),
    register("CCR4", reg::CCR4, 0),
    register("DCR", reg::DCR, 0),
    register("DMAR", reg::DMAR, 0),
];

/// The registers of TIM14, with the reset values of section 19.4.
pub const TIM14_REGISTERS: &[ModelledRegister] = &[
    register("CR1", reg::CR1, 0),
    register("DIER", reg::DIER, 0),
    register("SR", reg::SR, 0),
    register("EGR", reg::EGR, 0),
    register("CCMR1", reg::CCMR1, 0),
    register("CCER", reg::CCER, 0),
    register("CNT", reg::CNT, 0),
    register("PSC", reg::PSC, 0),
    register("ARR", reg::ARR, 0xFFFF),
    register("CCR1", reg::CCR1, 0),
    register("OR", reg::OR, 0),
];

/// The registers of TIM16 and TIM17, with the reset values of section 20.3.
pub const TIM16_REGISTERS: &[ModelledRegister] = &[
    register("CR1", reg::CR1, 0),
    register("CR2", reg::CR2, 0),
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
    register("BDTR", reg::BDTR, 0),
    register("DCR", reg::DCR, 0),
    register("DMAR", reg::DMAR, 0),
];

/// The signals of TIM1 that the model has.
pub const TIM1_SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("CH3", Direction::Both),
    ("CH4", Direction::Both),
    ("CH1N", Direction::Out),
    ("CH2N", Direction::Out),
    ("CH3N", Direction::Out),
    ("BKIN", Direction::In),
    ("ETR", Direction::In),
];

/// The signals of TIM3, which has no ETR.
pub const TIM3_SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("CH3", Direction::Both),
    ("CH4", Direction::Both),
];

/// The signals of TIM16 and TIM17.
pub const TIM16_SIGNALS: &[(&str, Direction)] =
    &[("CH1", Direction::Both), ("CH1N", Direction::Out), ("BKIN", Direction::In)];

pub use microsim_stm32::timer::TIM14_SIGNALS;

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

#[cfg(test)]
pub(crate) mod tests;
