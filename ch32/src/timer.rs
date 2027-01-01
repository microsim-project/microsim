//! The timers TIM1 and TIM2: reference manual V1.9 chapters 10 and 11.
//!
//! They are timers of the STM32F1's kind, and share the model of the others:
//! see [`microsim_stm32::timer`], also for the timing and for what is not
//! modelled. Both have four channels and count up, down or centre-aligned. TIM1
//! has complementary outputs, the repetition counter and the break besides.
//!
//! The clock CK_INT is HCLK, "the HB bus clock" (sections 10.2.1 and 11.2.3.1).
//!
//! CAPOV and CAPLVL in TIMx_CTLR1 change what a capture leaves in TIMx_CHxCVR:
//! see `capture_mode` there. AFIO can give TIM1 the LSI as the input of channel
//! 1 (see [`crate::afio`]).
//!
//! Not modelled, and a fault: CAPLVL of TIM2, which cannot capture at both
//! edges, encoder modes 1 and 2, as of ST's timers, and accesses to a byte. The
//! manual names the registers R16, and does not say what the other half of a
//! word gets, so a half-word is a fault if that half has bits. TIM1_BDTR's
//! break by the clock security system does nothing, as the HSE does not fail
//! here.
// TODO: measure on hardware: which input encoder modes 1 and 2 count, whether
// CCxNP has a channel of TIM1 capture both edges, as the model does and figure
// 10-3 suggests, whether the second of two matches at consecutive ticks is
// missed, as on some of ST's timers, and whether TDE of TIM2 requests anything
// from the DMA, as table 8-2 has no such request.

use microsim_stm32::timer::{
    self, AOE, ARPE, BKE, BKP, CAPLVL, CAPOV, CCDS, CCPC, CCUS, CEN, CKD, CMS, COMDE, Capabilities,
    ClearInput, DIR, DTG, Field, LOCK, MMS, MOE, OCCS, OPM, OSSI, OSSR, TDE, TI1S, Tisel, UDIS,
    URS, c0, ois, oisn, reg,
};
use microsim_stm32::{Context, Description, Direction, ModelledRegister, PeripheralDescription};

/// Section 11.4.1 has CAPLVL for the "double-edge capture mode", for which
/// TIM2_CCER has no bits in section 11.4.9.
// TODO: measure on hardware whether TIM2 has the mode after all.
const TIM2_UNMODELLED: &[Field] =
    &[(reg::CR1, CAPLVL, "the level of a captured edge on TIM2 (TIM2_CTLR1 CAPLVL)")];

/// TIM1, chapter 10.
pub const TIM1: Capabilities = Capabilities {
    channels: 4,
    // Section 10.4.9: there is no CC4NP.
    negated: 3,
    // Section 10.4.1.
    cr1: CEN | UDIS | URS | OPM | DIR | CMS | ARPE | CKD | CAPOV | CAPLVL,
    // Section 10.4.3: bit 3 is reserved.
    smcr: 0xFFFF & !OCCS,
    // Table 10-2.
    triggers: [None, Some("TIM2_TRGO"), None, None],
    // Section 10.4.7, OCxCE: "Clear OC2REF bit zero once ETRF input is detected
    // high".
    clear_input: ClearInput::ExternalTrigger,
    // Section 10.4.7: OCxM has three bits.
    retriggerable: false,
    combined: false,
    asymmetric: false,
    ocm_3: false,
    // Section 10.4.2.
    cr2: CCPC
        | CCUS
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
    // Section 10.4.6.
    egr: c0::TIM1.egr & !timer::B2G,
    // Table 8-2.
    event_requests: &[("TRIG", TDE), ("COM", COMDE)],
    // Section 10.4.13.
    rcr: 0xFF,
    // Section 10.4.18.
    bdtr: DTG | LOCK | OSSI | OSSR | BKE | BKP | AOE | MOE,
    break_inputs: 1,
    af1: None,
    af2: 0,
    etr_sources: &[],
    tisel: Tisel::Absent,
    misses_matches: false,
    // BRK, UP, TRG and CC, section 6.3.
    interrupts: 4,
    copies_halves: false,
    ..c0::TIM1
};

/// TIM2, chapter 11.
pub const TIM2: Capabilities = Capabilities {
    // Section 11.4.9: there is no CCxNP.
    negated: 0,
    // Section 11.4.1.
    cr1: TIM1.cr1,
    // Section 11.4.3.
    smcr: TIM1.smcr,
    // Table 11-2.
    triggers: [Some("TIM1_TRGO"), None, None, None],
    clear_input: ClearInput::ExternalTrigger,
    // Section 11.4.7.
    retriggerable: false,
    combined: false,
    asymmetric: false,
    ocm_3: false,
    event_requests: &[],
    af1: None,
    tisel: Tisel::Absent,
    misses_matches: false,
    copies_halves: false,
    unmodelled: TIM2_UNMODELLED,
    ..c0::TIM3
};

const fn register(name: &'static str, offset: u32, reset: u32) -> ModelledRegister {
    ModelledRegister { name, offset, reset: Some(reset) }
}

/// The registers of TIM1, table 10-3.
pub const TIM1_REGISTERS: &[ModelledRegister] = &[
    register("CTLR1", reg::CR1, 0),
    register("CTLR2", reg::CR2, 0),
    register("SMCFGR", reg::SMCR, 0),
    register("DMAINTENR", reg::DIER, 0),
    register("INTFR", reg::SR, 0),
    register("SWEVGR", reg::EGR, 0),
    register("CHCTLR1", reg::CCMR1, 0),
    register("CHCTLR2", reg::CCMR2, 0),
    register("CCER", reg::CCER, 0),
    register("CNT", reg::CNT, 0),
    register("PSC", reg::PSC, 0),
    register("ATRLR", reg::ARR, 0xFFFF),
    register("RPTCR", reg::RCR, 0),
    register("CH1CVR", reg::CCR1, 0),
    register("CH2CVR", reg::CCR2, 0),
    register("CH3CVR", reg::CCR3, 0),
    register("CH4CVR", reg::CCR4, 0),
    register("BDTR", reg::BDTR, 0),
    register("DMACFGR", reg::DCR, 0),
    register("DMAADR", reg::DMAR, 0),
];

/// The registers of TIM2, table 11-3.
pub const TIM2_REGISTERS: &[ModelledRegister] = &[
    register("CTLR1", reg::CR1, 0),
    register("CTLR2", reg::CR2, 0),
    register("SMCFGR", reg::SMCR, 0),
    register("DMAINTENR", reg::DIER, 0),
    register("INTFR", reg::SR, 0),
    register("SWEVGR", reg::EGR, 0),
    register("CHCTLR1", reg::CCMR1, 0),
    register("CHCTLR2", reg::CCMR2, 0),
    register("CCER", reg::CCER, 0),
    register("CNT", reg::CNT, 0),
    register("PSC", reg::PSC, 0),
    register("ATRLR", reg::ARR, 0xFFFF),
    register("CH1CVR", reg::CCR1, 0),
    register("CH2CVR", reg::CCR2, 0),
    register("CH3CVR", reg::CCR3, 0),
    register("CH4CVR", reg::CCR4, 0),
    register("DMACFGR", reg::DCR, 0),
    register("DMAADR", reg::DMAR, 0),
];

/// The signals of TIM1.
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

/// The signals of TIM2.
pub const TIM2_SIGNALS: &[(&str, Direction)] = &[
    ("CH1", Direction::Both),
    ("CH2", Direction::Both),
    ("CH3", Direction::Both),
    ("CH4", Direction::Both),
    ("ETR", Direction::In),
];

/// Add TIM1.
pub fn tim1_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM1, description, cx);
}

/// Add TIM2.
pub fn tim2_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    timer::add(&TIM2, description, cx);
}

#[cfg(test)]
mod tests;
