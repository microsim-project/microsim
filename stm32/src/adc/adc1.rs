//! ADC1, the 14-bit ADC of the STM32U5: RM0456 rev 7 chapter 33, with the
//! limits of DS14216 rev 5 tables 105, 111 and 113.
//!
//! An async peripheral (see [`microsim_core::peripheral::task`]): the registers
//! are [`Regs`], and the function wakes for the next step of what the ADC does
//! and for its triggers. The common registers, the peripheral `ADC12`, are of
//! the same model.
//!
//! # Clock
//!
//! RCC_CCIPR3's ADCDACSEL gives the kernel clock, HCLK, the HSI16 or MSIK, and
//! PRESC of ADC12_CCR divides it. What happens shows at the first edge of HCLK
//! at or after it. A clock of the ADC outside 5 to 55 MHz is a finding.
//!
//! # Power
//!
//! DEEPPWD, which a reset sets, has to be cleared and then ADVREGEN set.
//! LDORDY is set tADCVREG_STUP later. ADCAL calibrates the offset in 885
//! cycles, or with ADCALLIN the linearity too in 31849. ADEN enables the ADC,
//! and ADRDY is set after three cycles and the shortest conversion. Using the
//! regulator without a look at LDORDY, before the longest time that the
//! datasheet gives, is a finding.
// TODO: measure on hardware: which conversion the start-up time has, and how
// long ADSTP, JADSTP and ADDIS take (the model: no time).
//!
//! ADC_CALFACT2 reads the factors of the last calibration with CAPTURE_COEF of
//! ADC_CALFACT set, and LATCH_COEF puts those written there into the ADC, as
//! section 33.4.8 has it. DEEPPWD loses them. A conversion without an offset
//! calibration is a finding, as its result has the chip's offset. One without
//! the linearity calibration, or without the extended mode, is less accurate,
//! which the model does not show.
//!
//! # Conversions
//!
//! ADSTART converts the regular channels of ADC_SQR1 to ADC_SQR4 and JADSTART
//! the injected ones of ADC_JSQR, at once or at each edge of the trigger that
//! EXTSEL or JEXTSEL selects (tables 307 and 308). The sampling begins 3
//! cycles of the kernel clock after the start, or 7 or 13 if PRESC divides by
//! 2 or 4. The next conversion of a sequence follows without a gap.
// DS14216 table 105 gives tLATR and tLATRINJ in 1/fADC. 13 of them and a
// conversion of 22 are more than the 26 of tTRIG, so these are taken to be
// cycles of the kernel clock, as those of ADC4 are in RM0456 table 330.
// TODO: measure on hardware, with PRESC above 2 too (the model: three cycles
// of the ADC's clock and one of the kernel clock).
//!
//! An injected start resets the regular conversion under way, which begins
//! again after the injected ones (section 33.4.20). CONT, DISCEN, JDISCEN,
//! JAUTO and AUTDLY act as sections 33.4.15, 33.4.20, 33.4.21 and 33.4.28 have
//! it.
// TODO: measure on hardware: when ADSTART is cleared with DISCNUM above 0 and
// a start by software (the model: after the last conversion of the subgroup),
// and what a regular trigger does while an interrupted sequence waits for the
// injected one (the model: nothing).
//!
//! The result is the nearest code to 16384 × V / VREF+, for the voltage as the
//! sampling ends. VREF+ is VDDA on a package that has both on a pin. On another
//! it is 2 V to VDDA, or VDDA below 2 V, and anything else is undefined. With
//! fewer bits, RES, the code is of so many. A differential channel converts the
//! difference to the pin of the next channel. A pin without a known voltage is
//! a finding, and has to be in analog mode (section 13.3.2).
//!
//! The oversampler adds up 1 to 1024 conversions of a channel. ADC_OFRy's
//! offset is taken off, OVSS shifts the sum and rounds it, ADC_GCOMP's gain
//! multiplies it, and LSHIFT shifts it to the left.
//!
//! Regular results go through a FIFO of eight, or with OVRMOD through a single
//! register. One that finds no room sets OVR. The DMA request of `ADC1_DMA` is
//! high while there is a result, but not while OVR is set. In one-shot mode,
//! the last item of the DMA's block ends the conversions, and ADC_DR keeps its
//! value until firmware clears DMNGT.
// TODO: measure on hardware: what a clear of EOC without a read of ADC_DR
// leaves in the FIFO (the model: the result), and ADSTP (the model: all).
//!
//! # Watchdogs
//!
//! AWD1 guards one channel or all of a group, and AWD2 and AWD3 those of their
//! masks. A result outside the window of LTRx and HTRx, 14 bits or the
//! oversampler's sum, sets AWDx and the signal of [`AWD`], which stays high
//! until a conversion is inside again or ADDIS. One of a channel that is not
//! guarded drives it low too (ES0587 rev 6 section 2.5.1, ES0499 rev 12 section
//! 2.8.1), but on the STM32U595 and STM32U5A5. AWDFILT1 has AWD1 wait for
//! several results outside, and its signal not.
// TODO: measure on hardware: how long after the end of a conversion the signal
// changes (the model: no time), and whether AWDFILT1 holds it back.
//!
//! # Findings about the use of the ADC
//!
//! - a start by software while EOC is set, without AUTDLY (section 33.4.16)
//! - JADSTP as an injected result comes, with HCLK faster than ten times the
//!   ADC's clock, which puts the result into ADC_JDR1 (ES0587 section 2.5.2)
//! - on revision Z, a pin converted while SYSCFG_CFGR1 does not have ANASWVDD
//!   set and BOOSTEN clear (ES0587 section 2.5.4), and on others one with VDDA
//!   below 2.4 V and both clear
//!
//! # Not modelled, and a fault
//!
//! - calibration factors other than the chip's or the default ones
//! - BULB and SMPTRIG, whose sampling times the manual leaves open
//! - TROVS without ROVSE, without a trigger, or with JOVSE or DISCNUM
//! - a regular trigger with AUTDLY during injected conversions, or before JEOS
//!   is cleared
//! - SSAT and USAT with the oversampler, a negative result under a watchdog,
//!   and a watchdog on the oversampler with GCOMP
//! - differential mode of a channel whose negative input is VSSA
//! - a DMA burst of more results than there are
//! - settings of a group written while its start bit is set, and DIFSEL and
//!   ADC12_CCR while the ADC is enabled or calibrates
//! - stopping the clock of the ADC in RCC then
//! - Stop mode with the ADC enabled or calibrating, in which it has no function
//!   (table 100)

use std::collections::VecDeque;
use std::sync::Arc;

use microsim_core::peripheral::task::{Async, Cx, Registers};
use microsim_core::peripheral::{BusCx, MemoryMapped, Size};
use microsim_core::sim::net::{Drive, DriverId, Electrical, Level, NetId};
use microsim_core::sim::{Time, first};
use microsim_core::{Finding, PeripheralFault};

use super::u5::{
    Analog, CCR_BITS, Clock, Common, Input, Inside, Outs, User, input, off_speed, refused,
    undefined,
};
use super::{code, hasty};
use crate::dmamux::request_of;
use crate::gate::{self, Gate, Hold};
use crate::limits::{StartUp, Started};
use crate::rcc::lanes;
use crate::trigger::{self, Triggers};
use crate::u5::{self, Line};
use crate::{Context, Description, ModelledRegister, Names, PeripheralDescription, Shared, mdf};

/// Offsets of the registers: sections 33.6 and 33.7.
pub mod reg {
    pub const ISR: u32 = 0x00;
    pub const IER: u32 = 0x04;
    pub const CR: u32 = 0x08;
    pub const CFGR1: u32 = 0x0C;
    pub const CFGR2: u32 = 0x10;
    /// ADC_SMPR1 and ADC_SMPR2.
    pub const SMPR: [u32; 2] = [0x14, 0x18];
    pub const PCSEL: u32 = 0x1C;
    /// ADC_SQR1 to ADC_SQR4.
    pub const SQR: [u32; 4] = [0x30, 0x34, 0x38, 0x3C];
    pub const DR: u32 = 0x40;
    pub const JSQR: u32 = 0x4C;
    /// ADC_OFR1 to ADC_OFR4.
    pub const OFR: [u32; 4] = [0x60, 0x64, 0x68, 0x6C];
    pub const GCOMP: u32 = 0x70;
    /// ADC_JDR1 to ADC_JDR4.
    pub const JDR: [u32; 4] = [0x80, 0x84, 0x88, 0x8C];
    /// ADC_AWD2CR and ADC_AWD3CR.
    pub const AWDCR: [u32; 2] = [0xA0, 0xA4];
    /// ADC_LTR1 to ADC_LTR3.
    pub const LTR: [u32; 3] = [0xA8, 0xB0, 0xB8];
    /// ADC_HTR1 to ADC_HTR3.
    pub const HTR: [u32; 3] = [0xAC, 0xB4, 0xBC];
    pub const DIFSEL: u32 = 0xC0;
    pub const CALFACT: u32 = 0xC4;
    pub const CALFACT2: u32 = 0xC8;
    /// ADC12_CCR, from the base of ADC1.
    pub const CCR: u32 = COMMON + 0x08;
    /// The common registers.
    pub const COMMON: u32 = 0x300;
}

// ADC_ISR and ADC_IER, sections 33.6.1 and 33.6.2.
pub const ADRDY: u32 = 1 << 0;
pub const EOSMP: u32 = 1 << 1;
pub const EOC: u32 = 1 << 2;
pub const EOS: u32 = 1 << 3;
pub const OVR: u32 = 1 << 4;
pub const JEOC: u32 = 1 << 5;
pub const JEOS: u32 = 1 << 6;
/// AWD1, the first of three.
pub const AWD1: u32 = 1 << 7;
/// The flags that firmware clears and enables the interrupt of.
const FLAGS: u32 = 0x3FF;
pub const LDORDY: u32 = 1 << 12;

// ADC_CR, section 33.6.3.
pub const ADEN: u32 = 1 << 0;
pub const ADDIS: u32 = 1 << 1;
pub const ADSTART: u32 = 1 << 2;
pub const JADSTART: u32 = 1 << 3;
pub const ADSTP: u32 = 1 << 4;
pub const JADSTP: u32 = 1 << 5;
pub const ADCALLIN: u32 = 1 << 16;
pub const CALINDEX: u32 = 0xF << 24;
pub const ADVREGEN: u32 = 1 << 28;
pub const DEEPPWD: u32 = 1 << 29;
pub const ADCAL: u32 = 1 << 31;
/// The bits that are set by writing 1, and that writing 0 leaves.
const COMMANDS: u32 = ADEN | ADDIS | ADSTART | JADSTART | ADSTP | JADSTP | ADCAL;
/// Those that only change while the ADC is disabled.
const POWER: u32 = ADCALLIN | ADVREGEN | DEEPPWD;

// ADC_CFGR1, section 33.6.4.
pub const DMNGT: u32 = 0b11;
pub const DMA_ONE_SHOT: u32 = 0b01;
pub const DMA_CIRCULAR: u32 = 0b11;
pub const MDF: u32 = 0b10;
pub const RES: u32 = 0b11 << 2;
pub const EXTSEL: u32 = 0x1F << 5;
pub const EXTEN: u32 = 0b11 << 10;
pub const OVRMOD: u32 = 1 << 12;
pub const CONT: u32 = 1 << 13;
pub const AUTDLY: u32 = 1 << 14;
pub const DISCEN: u32 = 1 << 16;
pub const DISCNUM: u32 = 0b111 << 17;
pub const JDISCEN: u32 = 1 << 20;
pub const AWD1SGL: u32 = 1 << 22;
pub const AWD1EN: u32 = 1 << 23;
pub const JAWD1EN: u32 = 1 << 24;
pub const JAUTO: u32 = 1 << 25;
pub const AWD1CH: u32 = 0x1F << 26;
/// Reserved bits, bit 31 of which "must be kept at reset value", 1.
const CFGR1_RESERVED: u32 = 1 << 31 | 1 << 21 | 1 << 15 | 1 << 4;
const CFGR1_RESET: u32 = 1 << 31;
/// The bits that may be written with ADSTART set, and with JADSTART.
const CFGR1_INJECTED: u32 = JAWD1EN | JDISCEN;
const CFGR1_REGULAR: u32 = AWD1EN | DISCNUM | DISCEN | CONT | OVRMOD | EXTEN | EXTSEL;

// ADC_CFGR2, section 33.6.5.
pub const ROVSE: u32 = 1 << 0;
pub const JOVSE: u32 = 1 << 1;
pub const OVSS: u32 = 0xF << 5;
pub const TROVS: u32 = 1 << 9;
pub const ROVSM: u32 = 1 << 10;
pub const BULB: u32 = 1 << 13;
pub const SWTRIG: u32 = 1 << 14;
pub const SMPTRIG: u32 = 1 << 15;
pub const OSR: u32 = 0x3FF << 16;
pub const LSHIFT: u32 = 0xF << 28;
const CFGR2_BITS: u32 =
    ROVSE | JOVSE | OVSS | TROVS | ROVSM | BULB | SWTRIG | SMPTRIG | OSR | LSHIFT;

// ADC_JSQR, section 33.6.14.
pub const JL: u32 = 0b11;
pub const JEXTSEL: u32 = 0x1F << 2;
pub const JEXTEN: u32 = 0b11 << 7;
const JSQR_BITS: u32 = 0xFBEF_BFFF;

// ADC_OFRy, section 33.6.15.
pub const OFFSET: u32 = 0xFF_FFFF;
pub const POSOFF: u32 = 1 << 24;
pub const USAT: u32 = 1 << 25;
pub const SSAT: u32 = 1 << 26;
pub const OFFSET_CH: u32 = 0x1F << 27;

// ADC_GCOMP, section 33.6.16.
pub const GCOMPCOEFF: u32 = 0x3FFF;
pub const GCOMP: u32 = 1 << 31;

// ADC_LTRy and ADC_HTRy, sections 33.6.20 to 33.6.25.
const THRESHOLD: u32 = 0x1FF_FFFF;
pub const AWDFILT1: u32 = 0b111 << 29;

// ADC_CALFACT, section 33.6.27.
pub const VALIDITY: u32 = 1 << 16;
pub const LATCH_COEF: u32 = 1 << 24;
pub const CAPTURE_COEF: u32 = 1 << 25;

/// The registers, with the reset values of section 33.6.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(0) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(DEEPPWD) },
    ModelledRegister { name: "CFGR1", offset: reg::CFGR1, reset: Some(CFGR1_RESET) },
    ModelledRegister { name: "CFGR2", offset: reg::CFGR2, reset: Some(0) },
    ModelledRegister { name: "SMPR1", offset: reg::SMPR[0], reset: Some(0) },
    ModelledRegister { name: "SMPR2", offset: reg::SMPR[1], reset: Some(0) },
    ModelledRegister { name: "PCSEL", offset: reg::PCSEL, reset: Some(0) },
    ModelledRegister { name: "SQR1", offset: reg::SQR[0], reset: Some(0) },
    ModelledRegister { name: "SQR2", offset: reg::SQR[1], reset: Some(0) },
    ModelledRegister { name: "SQR3", offset: reg::SQR[2], reset: Some(0) },
    ModelledRegister { name: "SQR4", offset: reg::SQR[3], reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "JSQR", offset: reg::JSQR, reset: Some(0) },
    ModelledRegister { name: "OFR1", offset: reg::OFR[0], reset: Some(0) },
    ModelledRegister { name: "OFR2", offset: reg::OFR[1], reset: Some(0) },
    ModelledRegister { name: "OFR3", offset: reg::OFR[2], reset: Some(0) },
    ModelledRegister { name: "OFR4", offset: reg::OFR[3], reset: Some(0) },
    ModelledRegister { name: "GCOMP", offset: reg::GCOMP, reset: Some(0) },
    ModelledRegister { name: "JDR1", offset: reg::JDR[0], reset: Some(0) },
    ModelledRegister { name: "JDR2", offset: reg::JDR[1], reset: Some(0) },
    ModelledRegister { name: "JDR3", offset: reg::JDR[2], reset: Some(0) },
    ModelledRegister { name: "JDR4", offset: reg::JDR[3], reset: Some(0) },
    ModelledRegister { name: "AWD2CR", offset: reg::AWDCR[0], reset: Some(0) },
    ModelledRegister { name: "AWD3CR", offset: reg::AWDCR[1], reset: Some(0) },
    ModelledRegister { name: "LTR1", offset: reg::LTR[0], reset: Some(0) },
    ModelledRegister { name: "HTR1", offset: reg::HTR[0], reset: Some(THRESHOLD) },
    ModelledRegister { name: "LTR2", offset: reg::LTR[1], reset: Some(0) },
    ModelledRegister { name: "HTR2", offset: reg::HTR[1], reset: Some(THRESHOLD) },
    ModelledRegister { name: "LTR3", offset: reg::LTR[2], reset: Some(0) },
    ModelledRegister { name: "HTR3", offset: reg::HTR[2], reset: Some(THRESHOLD) },
    ModelledRegister { name: "DIFSEL", offset: reg::DIFSEL, reset: Some(0) },
    ModelledRegister { name: "CALFACT", offset: reg::CALFACT, reset: Some(0) },
    ModelledRegister { name: "CALFACT2", offset: reg::CALFACT2, reset: Some(0) },
];

/// The common registers. Those of dual mode are "available only the devices
/// that support dual mode", which the chips with one ADC of this kind do not
/// (table 301).
pub const COMMON_REGISTERS: &[ModelledRegister] =
    &[ModelledRegister { name: "CCR", offset: reg::CCR - reg::COMMON, reset: Some(0) }];

/// The signals ADC_AWDx_OUT, for the timers.
pub const AWD: [&str; 3] = ["ADC1_AWD1", "ADC1_AWD2", "ADC1_AWD3"];

/// The regular triggers by EXTSEL: table 307.
const TRIGGERS: &[(u32, trigger::Input)] = &[
    (0, trigger::Input::Signal("TIM1_CH1")),
    (1, trigger::Input::Signal("TIM1_CH2")),
    (2, trigger::Input::Signal("TIM1_CH3")),
    (3, trigger::Input::Signal("TIM2_CH2")),
    (4, trigger::Input::Signal("TIM3_TRGO")),
    (5, trigger::Input::Signal("TIM4_CH4")),
    (6, trigger::Input::Exti(11)),
    (7, trigger::Input::Signal("TIM8_TRGO")),
    (8, trigger::Input::Signal("TIM8_TRGO2")),
    (9, trigger::Input::Signal("TIM1_TRGO")),
    (10, trigger::Input::Signal("TIM1_TRGO2")),
    (11, trigger::Input::Signal("TIM2_TRGO")),
    (12, trigger::Input::Signal("TIM4_TRGO")),
    (13, trigger::Input::Signal("TIM6_TRGO")),
    (14, trigger::Input::Signal("TIM15_TRGO")),
    (15, trigger::Input::Signal("TIM3_CH4")),
    (16, trigger::Input::Exti(15)),
    (18, trigger::Input::Signal("LPTIM1_CH1")),
    (19, trigger::Input::Signal("LPTIM2_CH1")),
    (20, trigger::Input::Signal("LPTIM3_CH1")),
    (21, trigger::Input::Signal("LPTIM4_OUT")),
];

/// The injected triggers by JEXTSEL: table 308.
const INJECTED_TRIGGERS: &[(u32, trigger::Input)] = &[
    (0, trigger::Input::Signal("TIM1_TRGO")),
    (1, trigger::Input::Signal("TIM1_CH4")),
    (2, trigger::Input::Signal("TIM2_TRGO")),
    (3, trigger::Input::Signal("TIM2_CH1")),
    (4, trigger::Input::Signal("TIM3_CH4")),
    (5, trigger::Input::Signal("TIM4_TRGO")),
    (6, trigger::Input::Exti(15)),
    (7, trigger::Input::Signal("TIM8_CH4")),
    (8, trigger::Input::Signal("TIM1_TRGO2")),
    (9, trigger::Input::Signal("TIM8_TRGO")),
    (10, trigger::Input::Signal("TIM8_TRGO2")),
    (11, trigger::Input::Signal("TIM3_CH3")),
    (12, trigger::Input::Signal("TIM3_TRGO")),
    (13, trigger::Input::Signal("TIM3_CH1")),
    (14, trigger::Input::Signal("TIM6_TRGO")),
    (15, trigger::Input::Signal("TIM15_TRGO")),
    (18, trigger::Input::Signal("LPTIM1_CH2")),
    (19, trigger::Input::Signal("LPTIM2_CH2")),
    (20, trigger::Input::Signal("LPTIM3_CH1")),
    (21, trigger::Input::Signal("LPTIM4_OUT")),
];

/// The channels, and those inside the chip: table 306.
const CHANNELS: usize = 20;
const VREFINT: usize = 0;
const VBAT: usize = 18;
const VSENSE: usize = 19;
/// The channels with a negative input that is a pin: figure 223.
const DIFFERENTIAL: u32 = 0x1_FFFE;

/// Cycles of the ADC's clock for which SMPx has a channel sampled: section
/// 33.4.13.
const SAMPLING: [u64; 8] = [5, 6, 12, 20, 36, 68, 391, 814];
/// Those that a conversion then takes, by RES: table 312.
const CONVERTING: [u64; 4] = [17, 15, 13, 11];
/// Those of tSTAB besides a conversion: DS14216 table 105.
const STABILISING: u64 = 3;
/// Those of a calibration, tOFF_CAL, and tCAL with the linearity: the same.
const OFFSET_CALIBRATION: u64 = 885;
const CALIBRATION: u64 = 31_849;

/// fADC, in Hz: DS14216 table 105.
const CLOCK: std::ops::RangeInclusive<u64> = 5_000_000..=55_000_000;

/// How many results ADC_DR's FIFO holds: section 33.4.26.
const FIFO: usize = 8;

/// The indices of the calibration factors, by CALINDEX: section 33.4.8.
const OFFSETS: usize = 0;
const LINEARITY: std::ops::RangeInclusive<usize> = 1..=7;
const INTERNAL_OFFSET: usize = 8;
const MODE: usize = 9;
/// The factors that a reset gives: table 309.
const DEFAULTS: [u32; 10] = [
    0x036D_0648,
    0x0004_0000,
    0x0000_0200,
    0x0080_0001,
    0x2000_4000,
    0x09EB_13D6,
    0x027A_04F5,
    0x8000_016A,
    0x8C02_7A00,
    0x3000_1100,
];
/// The factors that a calibration of this chip gives. No document has any.
// TODO: measure on hardware.
const FACTORS: [u32; 9] = [
    0x0371_0650,
    0x0004_1021,
    0x0010_0210,
    0x0081_0041,
    0x2010_4008,
    0x09EC_13D8,
    0x027B_04F7,
    0x8000_016C,
    0x8E02_7A00,
];
/// The calibration mode that is the extended one: section 33.4.8.
const EXTENDED: u32 = 0x0302_1100;

const RESERVED: &str = "a reserved bit or value of an ADC1 register";
const STARTED: &str = "a change of ADC1's settings of a group while ADSTART or JADSTART is set";
const ENABLED: &str =
    "a change of DEEPPWD, ADVREGEN, ADCALLIN, ADC1_DIFSEL or ADC12_CCR while ADC1 is not disabled";
const IDLE: &str = "an access to a calibration factor of ADC1 without ADEN or while it converts";

/// The two groups of channels.
const REGULAR: usize = 0;
const INJECTED: usize = 1;

/// Add the ADC.
///
/// # Panics
///
/// If the description lacks what it needs.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let name = &description.name;
    let &[irq] = description.interrupts.as_slice() else { panic!("ADC1 has one interrupt") };
    let base = description.base;
    // Any four addresses of the ADC's own do.
    let mut triggers = |which: u32, by, table| {
        [0u32, 1].map(|edge| Triggers::new(base + 2 * which + edge, by, table, cx))
    };
    let triggers = [
        triggers(0, "ADC1's trigger", TRIGGERS),
        triggers(1, "ADC1's injected trigger", INJECTED_TRIGGERS),
    ];
    let regs = Regs {
        base,
        names: Names::new(description),
        gate: cx.gate(name),
        irq,
        wiring: Wiring::new(name, chip, cx).map(Arc::new),
        isr: 0,
        ier: 0,
        cfgr1: CFGR1_RESET,
        cfgr2: 0,
        smpr: [0; 2],
        pcsel: 0,
        sqr: [0; 4],
        jsqr: 0,
        ofr: [0; 4],
        gcomp: 0,
        awdcr: [0; 2],
        ltr: [0; 3],
        htr: [THRESHOLD; 3],
        difsel: 0,
        common: Common::RESET,
        power: DEEPPWD,
        calindex: 0,
        regulator: None,
        regulator_due: None,
        is_regulated: false,
        has_waited: false,
        calibrated_at: None,
        factors: DEFAULTS,
        written: [None; 10],
        calfact: 0,
        calfact2: 0,
        enabled: false,
        ready_at: None,
        triggers,
        groups: [Group::default(); 2],
        is_pending: false,
        job: None,
        fifo: VecDeque::new(),
        dr: Some(0),
        jdr: [Some(0); 4],
        injected_last: None,
        outside: 0,
        masked: [false; 3],
        is_over: false,
        requested: None,
        interrupted_before: false,
        changed_at: 0,
        user: User::default(),
    };
    let size = description.size;
    let id = cx.builder.peripheral(name, base, base + (size - 1), Async::new(regs, behaviour));
    let common = base + reg::COMMON;
    cx.claim(id, common, common + (size - 1));
}

/// Add the common registers, which are the ADC's.
pub fn common_add(_: &PeripheralDescription, _: &Description, _: &mut Context) {}

/// What the ADC is connected to, on a chip with rails.
struct Wiring {
    /// The channels that are pins.
    pins: [Option<Input>; CHANNELS],
    analog: Analog,
    regulator: StartUp,
    request: DriverId,
    request_signal: String,
    /// The signal whose changes tell the MDF of a result.
    modulator: (NetId, DriverId),
    outs: Outs,
}

impl Wiring {
    fn new(name: &str, chip: &Description, cx: &mut Context) -> Option<Wiring> {
        let analog = Analog::new(name, chip, cx)?;
        let request_signal = request_of(name, "");
        let net = cx.signal(&request_signal);
        let modulator = cx.signal(mdf::ADC_SIGNAL);
        Some(Wiring {
            pins: std::array::from_fn(|channel| input(name, channel, chip, cx)),
            analog,
            regulator: StartUp::of(chip, "tADCVREG_STUP(ADC1)", cx),
            request: cx.sim.driver_add(net, Electrical::PLACEHOLDER),
            request_signal,
            modulator: (modulator, cx.sim.driver_add(modulator, Electrical::PLACEHOLDER)),
            outs: Outs::new(AWD, cx),
        })
    }
}

/// Take the ADC through its steps, and start it on its triggers.
async fn behaviour(cx: Cx<Regs>) {
    if cx.regs(|regs| regs.wiring.is_none()) {
        return;
    }
    cx.access(|regs, bus| regs.wiring().outs.reset(bus));
    loop {
        let wake = cx.access(|regs, bus| {
            regs.catch_up(bus).unwrap_or_else(|fault| {
                bus.fault(fault);
                None
            })
        });
        let nets: Vec<_> =
            cx.regs(|regs| regs.triggers.as_flattened().iter().filter_map(Triggers::net).collect());
        first(
            [cx.written(), cx.clock_changed()]
                .into_iter()
                .chain(wake.map(|cycle| cx.until(cycle)))
                .chain(nets.into_iter().map(|net| cx.changed(net))),
        )
        .await;
    }
}

/// A group of channels, and how far its sequence is.
#[derive(Clone, Copy, Debug)]
struct Group {
    /// ADSTART or JADSTART.
    started: bool,
    /// The conversions left of those that a start or a trigger asked for.
    left: usize,
    /// The place in the sequence, and what the oversampler has of the channel
    /// there: how many conversions, and their sum if all are known.
    position: usize,
    samples: u32,
    sum: Option<u32>,
    /// With AUTDLY, firmware has not taken the last results yet.
    waits: bool,
}

impl Default for Group {
    fn default() -> Self {
        Group { started: false, left: 0, position: 0, samples: 0, sum: Some(0), waits: false }
    }
}

/// A conversion under way, by ticks of [`Clock`].
#[derive(Clone, Copy, Debug)]
struct Job {
    group: usize,
    channel: usize,
    sampled_at: u64,
    done_at: u64,
    /// The code, once it is sampled: None if the voltage is not known.
    code: Option<Option<u16>>,
}

/// The registers, and what the ADC does.
#[derive(Clone)]
pub struct Regs {
    base: u32,
    names: Names,
    gate: Gate,
    irq: u32,
    wiring: Option<Arc<Wiring>>,
    /// The flags of ADC_ISR but LDORDY.
    isr: u32,
    ier: u32,
    cfgr1: u32,
    cfgr2: u32,
    smpr: [u32; 2],
    pcsel: u32,
    sqr: [u32; 4],
    jsqr: u32,
    ofr: [u32; 4],
    gcomp: u32,
    awdcr: [u32; 2],
    ltr: [u32; 3],
    htr: [u32; 3],
    difsel: u32,
    common: Common,
    /// The bits of [`POWER`], and CALINDEX.
    power: u32,
    calindex: usize,
    /// When ADVREGEN was set, while it is, and when LDORDY is to be.
    regulator: Option<Time>,
    regulator_due: Option<Time>,
    /// LDORDY.
    is_regulated: bool,
    /// Firmware has seen LDORDY.
    has_waited: bool,
    /// The tick at which a calibration ends.
    calibrated_at: Option<u64>,
    /// The factors inside the ADC, and those written since they were latched.
    factors: [u32; 10],
    written: [Option<u32>; 10],
    calfact: u32,
    calfact2: u32,
    /// ADEN, and the tick at which ADRDY is to be set.
    enabled: bool,
    ready_at: Option<u64>,
    /// Those of each group, for rising edges and for falling ones.
    triggers: [[Triggers; 2]; 2],
    groups: [Group; 2],
    /// A regular start came during injected conversions.
    is_pending: bool,
    job: Option<Job>,
    /// The results not read yet, and what ADC_DR reads without one.
    fifo: VecDeque<Option<u32>>,
    dr: Option<u32>,
    jdr: [Option<u32>; 4],
    /// The last injected result: its cycle, its place, and what ADC_JDRy had
    /// before.
    injected_last: Option<(u64, usize, Option<u32>)>,
    /// How many results in a row were outside AWD1's window.
    outside: u32,
    /// The watchdogs whose thresholds were written during the conversion.
    masked: [bool; 3],
    /// The DMA has moved the last item of its block, in one-shot mode.
    is_over: bool,
    /// The level that the DMA request was last driven to.
    requested: Option<bool>,
    /// The interrupt request before its last change, and the cycle of that.
    interrupted_before: bool,
    changed_at: u64,
    /// The clock that RCC has to keep for it.
    user: User,
}

impl Regs {
    fn wiring(&self) -> Arc<Wiring> {
        self.wiring.clone().expect("a chip without rails has no access to ADC1")
    }

    /// RES.
    fn res(&self) -> usize {
        ((self.cfgr1 & RES) >> 2) as usize
    }

    /// The number of bits of a code, and how many fewer than 14 they are.
    fn bits(&self) -> (u32, u32) {
        let fewer = 2 * self.res() as u32;
        (14 - fewer, fewer)
    }

    fn has(&self, bits: u32) -> bool {
        self.cfgr1 & bits != 0
    }

    /// Whether a hardware trigger starts `group`, and not software.
    fn is_triggered(&self, group: usize) -> bool {
        if group == REGULAR { self.has(EXTEN) } else { self.jsqr & JEXTEN != 0 }
    }

    /// Whether the oversampler adds up the conversions of `group`.
    fn is_oversampled(&self, group: usize) -> bool {
        self.cfgr2 & [ROVSE, JOVSE][group] != 0
    }

    /// Whether an injected start has the oversampler start the regular channel
    /// over: section 33.4.30.
    ///
    /// Table 318 has ROVSE and JOVSE without ROVSM as not supported, but the
    /// section says that "the regular oversampling mode is forced to resumed
    /// mode (ROVSM bit ignored)" with both.
    fn is_resumed(&self) -> bool {
        self.cfgr2 & (ROVSM | JOVSE | TROVS) != 0
    }

    fn is_idle(&self) -> bool {
        self.job.is_none() && self.groups.iter().all(|group| !group.started && group.left == 0)
    }

    /// Cycles of the ADC's clock that SMPx has `channel` sampled for.
    fn sampling(&self, channel: usize) -> u64 {
        SAMPLING[(self.smpr[channel / 10] >> (3 * (channel % 10)) & 0b111) as usize]
    }

    /// The channels of `group` in the order of their conversion.
    fn sequence(&self, group: usize) -> Vec<usize> {
        let field = |value: u32, shift: usize| (value >> shift & 0x1F) as usize;
        if group == INJECTED {
            let count = (self.jsqr & JL) as usize + 1;
            return (0..count).map(|place| field(self.jsqr, 9 + 6 * place)).collect();
        }
        // SQ1 is in the place of a fifth field after L.
        let count = (self.sqr[0] & 0xF) as usize + 1;
        (1..=count).map(|place| field(self.sqr[place / 5], 6 * (place % 5))).collect()
    }

    // ---- the clock ----

    fn clock(&self, cx: &BusCx) -> Result<Clock, PeripheralFault> {
        Clock::now(self.common.divider(), cx)
    }

    /// Ticks of `cycles` of the ADC's clock.
    fn ticks(clock: &Clock, cycles: u64) -> u64 {
        clock.ticks(2 * cycles)
    }

    /// Have RCC keep the kernel clock while the regulator is on, and refuse to
    /// close the gate of an ADC at work.
    fn user_follow(&mut self, cx: &mut BusCx) {
        self.user.follow(self.regulator.is_some(), self.gate, cx);
        let hold = if self.enabled || self.calibrated_at.is_some() {
            Hold::Unstoppable("stopping the clock of ADC1 while it is enabled or calibrates")
        } else {
            Hold::Idle
        };
        gate::hold_tell(self.gate, hold, cx);
    }

    // ---- what happens by itself ----

    /// Do what is due by the cycle being processed. The next cycle at which
    /// something is.
    fn catch_up(&mut self, cx: &mut BusCx) -> Result<Option<u64>, PeripheralFault> {
        let result = self.noting(cx.cycle, |regs| {
            regs.steps_take(cx)?;
            regs.triggers_take(cx)?;
            regs.steps_take(cx)
        });
        self.request_drive(cx);
        result?;
        self.next(cx)
    }

    /// The next cycle at which something happens by itself.
    fn next(&self, cx: &BusCx) -> Result<Option<u64>, PeripheralFault> {
        let job = self.job.map(|job| if job.code.is_none() { job.sampled_at } else { job.done_at });
        let tick = [self.calibrated_at, self.ready_at, job].into_iter().flatten().min();
        let mut due: Vec<u64> =
            self.regulator_due.iter().map(|&time| cx.clock.edge_at_or_after(time)).collect();
        if let Some(tick) = tick {
            due.push(self.clock(cx)?.cycle(tick, cx));
        }
        Ok(due.into_iter().min().map(|cycle| cycle.max(cx.cycle + 1)))
    }

    /// Whether `tick` has come.
    fn is_due(&self, tick: Option<u64>, cx: &BusCx) -> Result<Option<u64>, PeripheralFault> {
        let Some(tick) = tick else { return Ok(None) };
        Ok((self.clock(cx)?.cycle(tick, cx) <= cx.cycle).then_some(tick))
    }

    /// Take the steps that are due.
    fn steps_take(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.regulator_due.is_some_and(|time| time <= cx.time()) {
            self.regulator_due = None;
            self.is_regulated = true;
        }
        if self.is_due(self.calibrated_at, cx)?.is_some() {
            self.calibrated_at = None;
            for index in 0..FACTORS.len() {
                if self.power & ADCALLIN != 0 || !LINEARITY.contains(&index) {
                    self.factors[index] = FACTORS[index];
                }
            }
            // Section 33.4.8: "Once the calibration is complete, the value of
            // CALFACT[31:0] at CALINDEX[3:0] = 0b1001 is reset."
            self.factors[MODE] = DEFAULTS[MODE];
            self.user_follow(cx);
        }
        if self.is_due(self.ready_at, cx)?.is_some() {
            self.ready_at = None;
            self.isr |= ADRDY;
        }
        while let Some(mut job) = self.job {
            let next = if job.code.is_none() { job.sampled_at } else { job.done_at };
            if self.is_due(Some(next), cx)?.is_none() {
                break;
            }
            // One that faults is over, or its step stays due for ever.
            self.job = None;
            if let Some(code) = job.code {
                self.converted(job, code, cx)?;
            } else {
                job.code = Some(self.sample(job.channel, cx)?);
                if job.group == REGULAR {
                    self.isr |= EOSMP;
                }
                self.job = Some(job);
            }
        }
        Ok(())
    }

    /// Take the triggers up to now. The injected group goes first.
    fn triggers_take(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let mut times = Vec::new();
        for group in [INJECTED, REGULAR] {
            for triggers in &mut self.triggers[group] {
                times.extend(triggers.take_times(cx)?.into_iter().map(|time| (time, group)));
            }
        }
        times.sort_by_key(|&(time, _)| time);
        for (time, group) in times {
            if group == REGULAR {
                self.regular_trigger(time, cx)?;
            } else if self.groups[INJECTED].left == 0 && !self.groups[INJECTED].waits {
                self.start(INJECTED, time, cx)?;
            }
        }
        Ok(())
    }

    /// A regular trigger. One during the group's own conversions, or the delay
    /// after them, does nothing.
    fn regular_trigger(&mut self, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let [regular, injected] = self.groups;
        if self.is_over || regular.left > 0 || regular.waits {
            return Ok(());
        }
        if injected.waits || injected.left > 0 && self.has(AUTDLY) {
            // Section 33.4.28: "The conversion then starts at the end of the
            // delay of the injected sequence." In figure 245 it starts right
            // after the injected conversions, with JEOS set.
            return refused(
                "a regular trigger of ADC1 with AUTDLY during the injected conversions or before \
                 JEOS is cleared, for which section 33.4.28 and figure 245 differ",
            );
        }
        if injected.left == 0 {
            return self.start(REGULAR, time, cx);
        }
        // Section 33.4.20: "the regular sequence is executed at the end of the
        // injected sequence". With JAUTO they are one.
        self.is_pending = !self.has(JAUTO);
        Ok(())
    }

    // ---- starts ----

    /// The ticks from a start to the sampling: DS14216 table 105, tLATR and
    /// tLATRINJ, which is of one that resets a conversion.
    fn latency(clock: &Clock, resets: bool) -> u64 {
        let synchronising = u64::from(clock.divider > 1);
        2 * (if resets { 4 } else { 3 } * clock.divider + synchronising)
    }

    /// How many conversions a start of `group` asks for.
    fn length(&self, group: usize) -> usize {
        let left = self.sequence(group).len() - self.groups[group].position;
        let most = match group {
            INJECTED if self.has(JDISCEN) => 1,
            REGULAR if self.cfgr2 & TROVS != 0 => 1,
            REGULAR if self.has(DISCEN) => ((self.cfgr1 & DISCNUM) >> 17) as usize + 1,
            _ => left,
        };
        left.min(most)
    }

    /// Start converting `group` for a trigger at `time`, or for its start bit.
    fn start(&mut self, group: usize, time: Time, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.start_check(group, cx)?;
        let clock = self.clock(cx)?;
        self.groups[group].left = self.length(group);
        let mut resets = false;
        if group == INJECTED {
            resets = self.abort(cx);
            if self.is_resumed() {
                (self.groups[REGULAR].samples, self.groups[REGULAR].sum) = (0, Some(0));
            }
        }
        self.begin(group, clock.tick(time, cx) + Self::latency(&clock, resets), &clock, cx)
    }

    /// Check what a start of `group` needs.
    fn start_check(&self, group: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let wiring = self.wiring();
        let sequence = self.sequence(group);
        for &channel in &sequence {
            self.channel_check(channel, &wiring)?;
        }
        if sequence.len() > 1 && self.htr[0] & AWDFILT1 != 0 && self.is_guarded(0, group, None) {
            return undefined("AWDFILT1 in ADC1_HTR1 with several channels in the sequence");
        }
        if group == INJECTED
            && self.gcomp & GCOMP != 0
            && self.is_oversampled(REGULAR)
            && !self.is_resumed()
        {
            return undefined("GCOMP with ROVSE and injected conversions without ROVSM");
        }
        wiring.analog.supply(cx)?;
        self.factors_check(cx)
    }

    /// Check the calibration factors for a conversion.
    fn factors_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let is = |expected: &[u32], indices: &[usize]| {
            indices.iter().all(|&index| self.factors[index] == expected[index])
        };
        let (offsets, linearity) = ([OFFSETS, INTERNAL_OFFSET], LINEARITY.collect::<Vec<usize>>());
        if is(&DEFAULTS, &offsets) {
            hasty("an ADC1 conversion without a calibration (ADCAL, ADC1_CALFACT2)", cx);
        } else if !is(&FACTORS, &offsets) {
            return refused("an ADC1 conversion with calibration factors of another chip");
        }
        if !is(&DEFAULTS, &linearity) && !is(&FACTORS, &linearity) {
            return refused("an ADC1 conversion with linearity factors of another chip");
        }
        Ok(())
    }

    /// Refuse a channel that the chip lacks, that is off or not preselected.
    fn channel_check(&self, channel: usize, wiring: &Wiring) -> Result<(), PeripheralFault> {
        match channel {
            CHANNELS.. => return refused(RESERVED),
            VREFINT => self.common.channel_check(Inside::Vrefint)?,
            VBAT => self.common.channel_check(Inside::Vbat)?,
            VSENSE => self.common.channel_check(Inside::Vsense)?,
            channel => {
                let is_differential = self.difsel >> channel & 1 != 0;
                let last = channel + usize::from(is_differential);
                if wiring.pins[channel..=last].iter().any(Option::is_none) {
                    return refused("a channel of ADC1 that the package has no pin for");
                }
            }
        }
        if self.pcsel >> channel & 1 == 0 {
            return undefined("a conversion of a channel whose bit in ADC1_PCSEL is clear");
        }
        Ok(())
    }

    /// Report the regulator in use before it may be ready.
    fn ready_check(&self, cx: &mut BusCx) {
        let Some(since) = self.regulator else { return };
        if !self.has_waited && cx.time() < Started::after(since, self.wiring().regulator).latest {
            cx.report(Finding::busy(cx.time(), "ADC1, whose regulator may not be ready yet"));
        }
    }

    /// Report an ADC clock outside its range.
    fn speed_check(clock: &Clock, cx: &mut BusCx) {
        if !CLOCK.contains(&clock.hz(cx)) {
            off_speed("ADC1, whose clock is outside 5 to 55 MHz", cx);
        }
    }

    // ---- conversions ----

    /// Begin sampling the channel of `group` that is next, at `tick`.
    fn begin(
        &mut self,
        group: usize,
        tick: u64,
        clock: &Clock,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let Some(&channel) = self.sequence(group).get(self.groups[group].position) else {
            return undefined("a sequence of ADC1 that was made shorter than where it is");
        };
        self.masked = [false; 3];
        let sampled_at = tick + Self::ticks(clock, self.sampling(channel));
        let done_at = sampled_at + Self::ticks(clock, CONVERTING[self.res()]);
        self.job = Some(Job { group, channel, sampled_at, done_at, code: None });
        if cx.shared::<Shared>().u5.adc1_samplings.is_heard {
            let sampling = (clock.time(tick, cx), clock.time(sampled_at, cx));
            let is_divided = clock.divider > 1;
            cx.shared_mut::<Shared>().u5.adc1_samplings.push(sampling, is_divided);
        }
        Ok(())
    }

    /// End the conversion under way, if there is one. Whether there was.
    fn abort(&mut self, cx: &mut BusCx) -> bool {
        let Some(job) = self.job.take() else { return false };
        if job.code.is_none() && cx.shared::<Shared>().u5.adc1_samplings.is_heard {
            let now = cx.time();
            cx.shared_mut::<Shared>().u5.adc1_samplings.cut(now);
        }
        true
    }

    /// Go on with what waits for the ADC, at `tick`.
    fn proceed(&mut self, tick: u64, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.job.is_some() {
            return Ok(());
        }
        let clock = self.clock(cx)?;
        let [regular, injected] = self.groups;
        if injected.left > 0 {
            return self.begin(INJECTED, tick, &clock, cx);
        }
        if regular.left > 0 {
            // Section 33.4.28: "in auto-injected mode …, a new regular
            // conversion can start only when the automatic delay of the
            // previous injected sequence … has ended".
            let waits = regular.waits || self.has(JAUTO) && injected.waits;
            return if waits { Ok(()) } else { self.begin(REGULAR, tick, &clock, cx) };
        }
        if std::mem::take(&mut self.is_pending) {
            self.start_check(REGULAR, cx)?;
            self.groups[REGULAR].left = self.length(REGULAR);
            return self.begin(REGULAR, tick, &clock, cx);
        }
        Ok(())
    }

    /// Sample `channel`. The code, if the voltage is known.
    fn sample(&self, channel: usize, cx: &mut BusCx) -> Result<Option<u16>, PeripheralFault> {
        let wiring = self.wiring();
        let vdda = wiring.analog.supply(cx)?;
        // DS14216 rev 5 table 105: "VDDA" below 2 V, and at least 2 V from
        // there.
        let vref = wiring.analog.reference(vdda, vdda.min(2.0), cx)?;
        let sampled = self.clock(cx)?.duration(2 * self.sampling(channel), cx);
        let mut inside =
            |channel| wiring.analog.inside(channel, &self.common, sampled, cx).map(Some);
        let pin = |channel: usize, cx: &mut BusCx| {
            wiring.analog.pin(wiring.pins[channel].expect("checked at the start"), vdda, cx)
        };
        let volts = match channel {
            VREFINT => inside(Inside::Vrefint)?,
            VBAT => inside(Inside::Vbat)?,
            VSENSE => inside(Inside::Vsense)?,
            _ if self.difsel >> channel & 1 != 0 => {
                // Figure 223, and ST's HAL, have the next channel's pin as the
                // negative input. Section 33.4.7 has "VINN[i-1]".
                let (positive, negative) = (pin(channel, cx)?, pin(channel + 1, cx)?);
                match positive.zip(negative) {
                    Some((positive, negative)) => {
                        // DS14216 table 105: VCMIV is VREF+ / 2 ± 10 %.
                        let common = f64::midpoint(positive, negative) / (vref / 2.0);
                        if !(0.9..=1.1).contains(&common) {
                            return undefined(
                                "a differential conversion of ADC1 whose inputs are not biased at \
                                 VREF+ / 2 within 10 %",
                            );
                        }
                        Some(f64::midpoint(vref, positive - negative))
                    }
                    None => None,
                }
            }
            _ => pin(channel, cx)?,
        };
        Ok(volts.map(|volts| code(volts, vref, self.bits().0)))
    }

    /// The conversion of `job` ends, with `code` if it is known.
    fn converted(
        &mut self,
        job: Job,
        code: Option<u16>,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        let is_oversampled = self.is_oversampled(job.group);
        let ratio = if is_oversampled { ((self.cfgr2 & OSR) >> 16) + 1 } else { 1 };
        let group = &mut self.groups[job.group];
        group.samples += 1;
        group.sum = group.sum.zip(code).map(|(sum, code)| sum + u32::from(code));
        if group.samples < ratio {
            if job.group == REGULAR && self.cfgr2 & TROVS != 0 {
                group.left = 0;
                return Ok(());
            }
            return self.proceed(job.done_at, cx);
        }
        group.samples = 0;
        let sum = group.sum.replace(0);
        let result = sum.map(|sum| self.result(job, sum)).transpose()?;
        self.watch(job, result.map(|(_, compared)| compared), cx)?;
        let data = result.map(|(data, _)| data);
        let group = self.groups[job.group];
        let is_last = group.position + 1 == self.sequence(job.group).len();
        let is_for_mdf = job.group == REGULAR && self.cfgr1 & DMNGT == MDF;
        if job.group == REGULAR {
            self.store(data);
        } else {
            let before = std::mem::replace(&mut self.jdr[group.position], data);
            self.injected_last = Some((cx.cycle, group.position, before));
            self.isr |= JEOC;
        }
        self.advance(job.group, is_last);
        if is_for_mdf {
            self.modulator_give(cx)?;
        }
        self.proceed(job.done_at, cx)
    }

    /// A conversion of `group` is over, which `is_last` of its sequence.
    fn advance(&mut self, which: usize, is_last: bool) {
        let is_delayed = self.has(AUTDLY);
        let is_triggered = self.is_triggered(which);
        let group = &mut self.groups[which];
        group.left -= 1;
        group.position = if is_last { 0 } else { group.position + 1 };
        // Section 33.4.28: "The delay is inserted after each regular conversion
        // … and after each sequence of injected conversions".
        group.waits = is_delayed && (which == REGULAR || is_last);
        let is_over = group.left == 0;
        if is_last {
            self.isr |= [EOS, JEOS][which];
        }
        if !is_over {
            return;
        }
        if which == REGULAR && self.has(JAUTO) {
            self.groups[INJECTED].left = self.sequence(INJECTED).len();
        }
        if which == REGULAR && self.has(CONT) {
            self.groups[REGULAR].left = self.sequence(REGULAR).len();
        } else if !is_triggered {
            self.groups[which].started = false;
        }
    }

    /// What the data register gets of `sum`, and what the watchdogs compare:
    /// section 33.4.26.
    fn result(&self, job: Job, sum: u32) -> Result<(u32, i64), PeripheralFault> {
        let is_oversampled = self.is_oversampled(job.group);
        let (bits, fewer) = self.bits();
        let mut value = i64::from(sum);
        let offset = self
            .ofr
            .iter()
            .find(|&&ofr| ofr & OFFSET != 0 && (ofr & OFFSET_CH) >> 27 == job.channel as u32);
        if let Some(ofr) = offset {
            let mut offset = i64::from(ofr & OFFSET);
            if !is_oversampled {
                // Table 313, and "the offset value must be lower than the
                // maximum conversion value".
                if offset > 0x3FFF || offset & ((1 << fewer) - 1) != 0 {
                    return undefined("an offset in ADC1_OFRy with bits outside its resolution");
                }
                offset >>= fewer;
            }
            value += if ofr & POSOFF != 0 { offset } else { -offset };
            let saturation = ofr & (SSAT | USAT);
            if saturation != 0 && is_oversampled {
                return refused("SSAT or USAT in ADC1_OFRy with the oversampler");
            }
            // Table 315. It has 0xE000 for 0 - 0x2000 with USAT, unlike its
            // other rows and table 314, which end at 0.
            value = match saturation {
                0 => value,
                SSAT => value.clamp(-(1 << (bits - 1)), (1 << (bits - 1)) - 1),
                USAT => value.clamp(0, (1 << bits) - 1),
                _ => return undefined("SSAT together with USAT in ADC1_OFRy"),
            };
        }
        let mut compared = value << if is_oversampled { 0 } else { fewer };
        if is_oversampled {
            let shift = (self.cfgr2 & OVSS) >> 5;
            value = (value + (1 << shift >> 1)) >> shift;
        }
        if self.gcomp & GCOMP != 0 {
            if value.unsigned_abs() >= 1 << 17 {
                return undefined("GCOMP of ADC1_GCOMP on a result of 18 bits or more");
            }
            value = (value * i64::from(self.gcomp & GCOMPCOEFF) + (1 << 11)) >> 12;
            // The gain comes after the shift, and the comparison before it but
            // after the gain.
            if is_oversampled && (0..3).any(|which| self.is_guarded(which, job.group, None)) {
                return refused("a watchdog of ADC1 on the oversampler with GCOMP");
            }
            compared = value << fewer;
        }
        Ok(((value << ((self.cfgr2 & LSHIFT) >> 28)) as u32, compared))
    }

    /// Put a regular result where ADC_DR reads it: section 33.4.26.
    ///
    /// Figure 241 has the result after an overrun in the FIFO. The section says
    /// that "if OVR remains at 1, further conversions occur but the result data
    /// are also discarded".
    fn store(&mut self, data: Option<u32>) {
        if self.has(OVRMOD) {
            if self.isr & EOC != 0 {
                self.isr |= OVR;
            }
            self.fifo.clear();
        } else {
            if self.fifo.len() == FIFO {
                self.isr |= OVR;
            }
            if self.isr & OVR != 0 {
                return;
            }
        }
        self.fifo.push_back(data);
        self.isr |= EOC;
    }

    /// Whether watchdog `which` guards `channel` of `group`, or any channel of
    /// it: table 316.
    fn is_guarded(&self, which: usize, group: usize, channel: Option<usize>) -> bool {
        if which == 0 {
            let single = (self.cfgr1 & AWD1CH) >> 26;
            return self.has([AWD1EN, JAWD1EN][group])
                && channel.is_none_or(|channel| !self.has(AWD1SGL) || single == channel as u32);
        }
        let mask = self.awdcr[which - 1];
        channel.map_or(mask != 0, |channel| mask >> channel & 1 != 0)
    }

    /// Compare `value` with the windows that guard the channel of `job`.
    fn watch(
        &mut self,
        job: Job,
        value: Option<i64>,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        for which in 0..3 {
            if !self.is_guarded(which, job.group, Some(job.channel)) {
                // ES0587 rev 6 section 2.5.1 and ES0499 rev 12 section 2.8.1:
                // the signal "is also reset at the end of conversion of
                // non-guarded channels". ES0553 rev 6 does not have that.
                if u5::line(cx) != Line::U595 {
                    self.wiring().outs.drive(which, false, cx);
                }
                continue;
            }
            if self.masked[which] {
                continue;
            }
            let (low, high) = (self.ltr[which], self.htr[which] & THRESHOLD);
            // Table 317. A reset sets the bits of HTRx, which then is above
            // every result.
            let unused = (1 << self.bits().1) - 1;
            let is_bad = |threshold| threshold & unused != 0 && threshold != THRESHOLD;
            if !self.is_oversampled(job.group) && (is_bad(low) || is_bad(high)) {
                return undefined(
                    "a threshold of ADC1's watchdogs with bits below its resolution (table 317)",
                );
            }
            let Some(value) = value else {
                let by = "ADC1's watchdog after a conversion of an unknown voltage";
                cx.report(Finding::undefined_register(cx.time(), by));
                continue;
            };
            if value < 0 {
                return refused("a negative result under a watchdog of ADC1");
            }
            let is_outside = !(i64::from(low)..=i64::from(high)).contains(&value);
            let mut is_event = is_outside;
            if which == 0 {
                self.outside = if is_outside { self.outside + 1 } else { 0 };
                is_event = self.outside > (self.htr[0] & AWDFILT1) >> 29;
            }
            if is_event {
                self.isr |= AWD1 << which;
            }
            self.wiring().outs.drive(which, is_outside, cx);
        }
        Ok(())
    }

    /// The results of `group` are taken: a conversion that waited for that with
    /// AUTDLY starts.
    fn taken(&mut self, group: usize, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if std::mem::take(&mut self.groups[group].waits) {
            let tick = self.clock(cx)?.tick(cx.time(), cx);
            self.proceed(tick, cx)?;
        }
        Ok(())
    }

    /// End the conversions of `group`, and start its sequence over.
    fn stop(&mut self, group: usize, cx: &mut BusCx) {
        self.groups[group] = Group::default();
        if group == REGULAR {
            self.is_pending = false;
            if self.has(JAUTO) {
                self.stop(INJECTED, cx);
            }
        }
        if self.job.is_some_and(|job| job.group == group) {
            self.abort(cx);
        }
    }

    // ---- the interrupt and the DMA ----

    fn interrupts_now(&self) -> bool {
        self.isr & self.ier != 0
    }

    /// Change something at `cycle`, keeping the interrupt request from before
    /// for that cycle: a flag requests the interrupt from the next.
    fn noting<T>(&mut self, cycle: u64, change: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.interrupts_now();
        let result = change(self);
        if self.interrupts_now() != before && self.changed_at != cycle {
            (self.interrupted_before, self.changed_at) = (before, cycle);
        }
        result
    }

    /// Whether the DMA is to read the results.
    fn is_for_dma(&self) -> bool {
        matches!(self.cfgr1 & DMNGT, DMA_ONE_SHOT | DMA_CIRCULAR) && !self.is_over
    }

    fn request_drive(&mut self, cx: &mut BusCx) {
        let requesting = self.is_for_dma() && !self.fifo.is_empty() && self.isr & OVR == 0;
        if self.requested != Some(requesting) {
            self.requested = Some(requesting);
            let drive = if requesting { Drive::High } else { Drive::Low };
            cx.drive(self.wiring().request, drive);
        }
    }

    /// Give the MDF the "16 least significant bits of the regular data
    /// register", which "resets the EOC flag": section 33.4.27.
    fn modulator_give(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some(data) = self.fifo.pop_front() else { return Ok(()) };
        self.dr = data;
        self.isr &= !EOC;
        cx.shared_mut::<Shared>().adc_data = defined(data, cx) as i16;
        let (net, driver) = self.wiring().modulator;
        let is_high = cx.nets.level(net) == Level::High;
        cx.drive(driver, if is_high { Drive::Low } else { Drive::High });
        self.taken(REGULAR, cx)
    }

    /// Read ADC_DR.
    fn result_take(&mut self, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if self.is_for_dma() && cx.outside() {
            let dma = &cx.shared::<Shared>().dma;
            let progress = dma.progress(&self.wiring().request_signal, None);
            if progress.is_some() && self.fifo.is_empty() {
                return refused("a DMA burst from ADC1_DR of more results than there are");
            }
            let is_last = progress.is_some_and(|dma| dma.left == 1 && !dma.is_followed);
            if is_last && self.cfgr1 & DMNGT == DMA_ONE_SHOT {
                let started = self.groups.map(|group| group.started);
                self.stop(REGULAR, cx);
                for (group, started) in self.groups.iter_mut().zip(started) {
                    group.started = started;
                }
                self.is_over = true;
                self.dr = self.fifo.pop_front().expect("checked above");
                self.fifo.clear();
                self.isr &= !EOC;
                return Ok(defined(self.dr, cx));
            }
        }
        if let Some(data) = self.fifo.pop_front() {
            self.dr = data;
        }
        self.isr &= !EOC;
        let data = defined(self.dr, cx);
        self.taken(REGULAR, cx)?;
        Ok(data)
    }

    // ---- registers ----

    fn cr(&self) -> u32 {
        let bit = |set, bit| if set { bit } else { 0 };
        self.power
            | (self.calindex as u32) << 24
            | bit(self.enabled, ADEN)
            | bit(self.groups[REGULAR].started, ADSTART)
            | bit(self.groups[INJECTED].started, JADSTART)
            | bit(self.calibrated_at.is_some(), ADCAL)
    }

    fn cr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let calindex = (value & CALINDEX) >> 24;
        if value & !(COMMANDS | POWER | CALINDEX) != 0 || calindex > MODE as u32 {
            return refused(RESERVED);
        }
        let commands = value & !self.cr() & COMMANDS;
        let is_pair = [ADSTART | JADSTART, ADSTP | JADSTP].contains(&commands);
        if commands.count_ones() > 1 && !is_pair {
            return undefined("several commands in one write of ADC1_CR");
        }
        self.calindex = calindex as usize;
        if (value ^ self.power) & POWER != 0 {
            self.power_set(value & POWER, cx)?;
        }
        match commands {
            0 => {}
            ADCAL => self.calibrate(cx)?,
            ADEN => self.enable(cx)?,
            ADDIS => self.disable(cx)?,
            _ if commands & (ADSTART | JADSTART) != 0 => {
                if commands & JADSTART != 0 {
                    self.injected_go(cx)?;
                }
                if commands & ADSTART != 0 {
                    self.go(cx)?;
                }
            }
            _ => self.stop_command(commands, cx)?,
        }
        self.user_follow(cx);
        Ok(())
    }

    /// DEEPPWD, ADVREGEN and ADCALLIN: section 33.4.6.
    fn power_set(&mut self, mut value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.enabled || self.calibrated_at.is_some() {
            return undefined(ENABLED);
        }
        if value & DEEPPWD != 0 {
            if value & !self.power & ADVREGEN != 0 {
                return undefined("ADVREGEN set in ADC1_CR together with DEEPPWD");
            }
            // "Setting DEEPPWD automatically disables the ADC voltage
            // regulator", and the calibration is lost.
            value &= !ADVREGEN;
            self.factors = DEFAULTS;
        }
        if (value ^ self.power) & ADVREGEN != 0 {
            let now = cx.time();
            let is_on = value & ADVREGEN != 0;
            self.regulator = is_on.then_some(now);
            self.regulator_due = is_on.then(|| now + self.wiring().regulator.chip);
            (self.is_regulated, self.has_waited) = (false, false);
        }
        self.power = value;
        Ok(())
    }

    /// ADCAL: section 33.4.8.
    ///
    /// "Make sure CAPTURE_COEF and LATCH_COEF in ADC_CALFACT are cleared", it
    /// says, but ST's HAL leaves LATCH_COEF set, so the model does not mind.
    fn calibrate(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.regulator.is_none() || self.enabled {
            return undefined("ADCAL in ADC1_CR without ADVREGEN, or with ADEN set");
        }
        self.ready_check(cx);
        self.wiring().analog.supply(cx)?;
        let clock = self.clock(cx)?;
        Self::speed_check(&clock, cx);
        let cycles = if self.power & ADCALLIN != 0 { CALIBRATION } else { OFFSET_CALIBRATION };
        self.calibrated_at = Some(clock.tick(cx.time(), cx) + Self::ticks(&clock, cycles));
        Ok(())
    }

    /// ADEN: section 33.4.9.
    fn enable(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if self.regulator.is_none() || self.calibrated_at.is_some() {
            return undefined("ADEN in ADC1_CR with ADVREGEN clear or during a calibration");
        }
        self.ready_check(cx);
        self.wiring().analog.supply(cx)?;
        let clock = self.clock(cx)?;
        Self::speed_check(&clock, cx);
        let start_up = STABILISING + SAMPLING[0] + CONVERTING[self.res()];
        self.enabled = true;
        self.ready_at = Some(clock.tick(cx.time(), cx) + Self::ticks(&clock, start_up));
        Ok(())
    }

    /// ADDIS.
    fn disable(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.enabled || self.groups.iter().any(|group| group.started) {
            return undefined("ADDIS in ADC1_CR with ADEN clear or a start bit set");
        }
        self.stop(REGULAR, cx);
        self.stop(INJECTED, cx);
        (self.enabled, self.ready_at) = (false, None);
        self.wiring().outs.reset(cx);
        Ok(())
    }

    /// Check what both start bits need.
    fn go_check(&self) -> Result<(), PeripheralFault> {
        if !self.enabled || self.ready_at.is_some() {
            return undefined("a start of ADC1 before it is enabled and ADRDY set");
        }
        if self.has(JAUTO) {
            if self.has(DISCEN | JDISCEN) || self.jsqr & JEXTEN != 0 {
                return undefined("JAUTO in ADC1_CFGR1 with DISCEN, JDISCEN or JEXTEN set");
            }
            let oversampled = self.cfgr2 & (ROVSE | JOVSE);
            if !matches!(oversampled, 0 | 0b11) {
                return undefined("JAUTO in ADC1_CFGR1 with only one of ROVSE and JOVSE");
            }
        }
        if self.cfgr2 & (ROVSE | JOVSE) == 0 && self.cfgr2 & OVSS != 0 {
            return refused("OVSS in ADC1_CFGR2 without the oversampler");
        }
        Ok(())
    }

    /// ADSTART.
    fn go(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.go_check()?;
        let is_triggered = self.is_triggered(REGULAR);
        let is_discontinuous = self.has(DISCEN) || self.cfgr2 & TROVS != 0;
        if self.has(CONT) && is_discontinuous {
            return undefined("CONT together with DISCEN or TROVS in ADC1_CFGR1 and ADC1_CFGR2");
        }
        if self.cfgr2 & TROVS != 0
            && (self.cfgr2 & (ROVSE | JOVSE) != ROVSE || !is_triggered || self.has(DISCNUM))
        {
            return refused(
                "TROVS in ADC1_CFGR2 without ROVSE or a hardware trigger, or with JOVSE or DISCNUM",
            );
        }
        self.groups[REGULAR].started = true;
        if is_triggered {
            return self.triggers_select(cx);
        }
        if self.is_over {
            return refused(
                "a start of ADC1 by software after the DMA's last item, with DMNGT still in \
                 one-shot mode",
            );
        }
        if self.isr & EOC != 0 && !self.has(AUTDLY) {
            cx.report(Finding::busy(cx.time(), "ADC1, started by software while EOC is set"));
        }
        self.groups[REGULAR].waits = false;
        self.groups[INJECTED].waits &= !self.has(JAUTO);
        if self.groups[INJECTED].left > 0 {
            self.is_pending = true;
            return Ok(());
        }
        self.start(REGULAR, cx.time(), cx)
    }

    /// JADSTART.
    fn injected_go(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.go_check()?;
        if self.has(JAUTO) {
            return undefined("JADSTART in ADC1_CR with JAUTO set");
        }
        self.groups[INJECTED].started = true;
        if self.is_triggered(INJECTED) {
            return self.triggers_select(cx);
        }
        self.groups[INJECTED].waits = false;
        self.start(INJECTED, cx.time(), cx)
    }

    /// ADSTP, JADSTP or both: section 33.4.18.
    fn stop_command(&mut self, commands: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let stops = [commands & ADSTP != 0, commands & JADSTP != 0];
        for group in [REGULAR, INJECTED] {
            if stops[group] && !self.groups[group].started {
                return undefined("ADSTP or JADSTP in ADC1_CR with its start bit clear");
            }
        }
        if stops[INJECTED] {
            self.injected_misplace(cx)?;
        }
        for group in [REGULAR, INJECTED] {
            if stops[group] {
                self.stop(group, cx);
            }
        }
        self.triggers_select(cx)?;
        let tick = self.clock(cx)?.tick(cx.time(), cx);
        self.proceed(tick, cx)
    }

    /// ES0587 rev 6 section 2.5.2: JADSTP "at the end of an injected
    /// conversion, exactly when the data are available" has them stored in
    /// ADC_JDR1, if HCLK is faster than ten times the ADC's clock.
    fn injected_misplace(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let Some((cycle, place, before)) = self.injected_last else { return Ok(()) };
        if cycle == cx.cycle && place > 0 && cx.clock.hz() > 10 * self.clock(cx)?.hz(cx) {
            self.jdr[0] = std::mem::replace(&mut self.jdr[place], before);
            let by = "ADC1, whose JADSTP as an injected result comes puts it into ADC1_JDR1 \
                      (ES0587 rev 6 section 2.5.2)";
            cx.report(Finding::erratum(cx.time(), by));
        }
        Ok(())
    }

    /// Watch the selected triggers of a group while its start bit is set, and
    /// else none.
    fn triggers_select(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let selections = [
            ((self.cfgr1 & EXTEN) >> 10, (self.cfgr1 & EXTSEL) >> 5),
            ((self.jsqr & JEXTEN) >> 7, (self.jsqr & JEXTSEL) >> 2),
        ];
        for (group, (edges, select)) in selections.into_iter().enumerate() {
            let is_watching = self.triggers[group].iter().any(|triggers| triggers.net().is_some());
            let started = self.groups[group].started;
            // A new selection forgets the edges of this cycle.
            if is_watching == (started && edges != 0) {
                continue;
            }
            for (which, triggers) in self.triggers[group].iter_mut().enumerate() {
                let is_on = started && edges >> which & 1 != 0;
                triggers.select(is_on.then_some((select, which == 1)), cx)?;
            }
        }
        Ok(())
    }

    /// Check a change of settings from `old` to `new`, whose bits `regular` do
    /// not change with ADSTART set, nor its bits `injected` with JADSTART.
    fn change_check(
        &self,
        [old, new]: [u32; 2],
        [regular, injected]: [u32; 2],
    ) -> Result<(), PeripheralFault> {
        let changed = old ^ new;
        let is_locked = |bits, group: usize| changed & bits != 0 && self.groups[group].started;
        if is_locked(regular, REGULAR) || is_locked(injected, INJECTED) {
            return undefined(STARTED);
        }
        Ok(())
    }

    fn cfgr1_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if (value ^ CFGR1_RESET) & CFGR1_RESERVED != 0 || (value & AWD1CH) >> 26 >= CHANNELS as u32
        {
            return refused(RESERVED);
        }
        self.change_check([self.cfgr1, value], [!CFGR1_INJECTED, !CFGR1_REGULAR])?;
        if value & DMNGT == 0 {
            self.is_over = false;
        }
        self.cfgr1 = value;
        self.request_drive(cx);
        Ok(())
    }

    fn cfgr2_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        if value & !CFGR2_BITS != 0 || (value & OVSS) >> 5 > 10 {
            return refused(RESERVED);
        }
        self.change_check([self.cfgr2, value], [u32::MAX, ROVSE | JOVSE])?;
        if value & (BULB | SMPTRIG | SWTRIG) != 0 {
            return refused("BULB, SMPTRIG or SWTRIG in ADC1_CFGR2");
        }
        self.cfgr2 = value;
        Ok(())
    }

    fn isr_write(&mut self, value: u32, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let cleared = self.isr & value;
        self.isr &= !value;
        if cleared & EOC != 0 {
            self.taken(REGULAR, cx)?;
        }
        if cleared & JEOS != 0 {
            self.taken(INJECTED, cx)?;
        }
        Ok(())
    }

    /// Whether the ADC is enabled and does not convert, as an access to a
    /// calibration factor needs it.
    fn idle_check(&self) -> Result<(), PeripheralFault> {
        if self.enabled && self.is_idle() { Ok(()) } else { undefined(IDLE) }
    }

    /// CAPTURE_COEF and LATCH_COEF: section 33.4.8.
    fn calfact_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        // VALIDITY is read-only, and the fields below it have no use.
        if value & !(CAPTURE_COEF | LATCH_COEF | VALIDITY) != 0 {
            return refused("a reserved bit or a field of delayed accesses in ADC1_CALFACT");
        }
        if value & LATCH_COEF != 0 {
            let has_factors = self.written[..=*LINEARITY.end()].iter().any(Option::is_some);
            if self.calfact & LATCH_COEF == 0 {
                self.idle_check()?;
                self.factors_latch();
            } else if has_factors {
                return undefined("LATCH_COEF in ADC1_CALFACT set again without being cleared");
            }
        }
        self.calfact = value & (CAPTURE_COEF | LATCH_COEF) | self.calfact & VALIDITY;
        Ok(())
    }

    /// Put the factors that were written into the ADC: "the non-uploaded index
    /// bytes are reset to their default value."
    fn factors_latch(&mut self) {
        let written = std::mem::take(&mut self.written);
        self.factors = std::array::from_fn(|index| written[index].unwrap_or(DEFAULTS[index]));
        if let Some(last) = written[*LINEARITY.end()] {
            // Table 309: index 7 has the internal offset in byte 2 as it is
            // written, and index 8 in byte 3 as it is read.
            let index = *LINEARITY.end();
            self.factors[index] = DEFAULTS[index] & 0xFFFF_0000 | last & 0xFFFF;
            self.factors[INTERNAL_OFFSET] =
                DEFAULTS[INTERNAL_OFFSET] & 0xFF_FFFF | (last >> 16 & 0xFF) << 24;
        }
    }

    fn calfact2_write(&mut self, value: u32) -> Result<(), PeripheralFault> {
        self.idle_check()?;
        // HAL leaves byte 0 of the mode as it was.
        let is_mode = |mode: u32| value & !0xFF == mode & !0xFF;
        if self.calindex == INTERNAL_OFFSET
            || self.calindex == MODE && !is_mode(EXTENDED) && !is_mode(DEFAULTS[MODE])
        {
            return refused("a reserved calibration factor or mode of ADC1 (table 309)");
        }
        self.written[self.calindex] = Some(value);
        self.calfact2 = value;
        // TODO: measure on hardware when VALIDITY is set (the model: at once).
        self.calfact |= VALIDITY;
        Ok(())
    }

    fn calfact2_read(&mut self) -> Result<u32, PeripheralFault> {
        if self.calfact & CAPTURE_COEF != 0 {
            self.idle_check()?;
            self.calfact2 = self.factors[self.calindex];
        }
        Ok(self.calfact2)
    }

    /// Check what may only change while the ADC is disabled.
    fn disabled_check(&self) -> Result<(), PeripheralFault> {
        if self.enabled || self.calibrated_at.is_some() { undefined(ENABLED) } else { Ok(()) }
    }

    /// The registers that hold settings, with their bits and those that ADSTART
    /// and JADSTART lock.
    fn setting(&mut self, offset: u32) -> Option<(&mut u32, u32, [u32; 2])> {
        const BOTH: [u32; 2] = [u32::MAX; 2];
        let at = |offsets: &[u32]| offsets.iter().position(|&at| at == offset);
        if let Some(which) = at(&reg::SMPR) {
            return Some((&mut self.smpr[which], 0x3FFF_FFFF, BOTH));
        }
        if let Some(which) = at(&reg::SQR) {
            let bits = [0x1F7D_F7CF, 0x1F7D_F7DF, 0x1F7D_F7DF, 0x7DF][which];
            return Some((&mut self.sqr[which], bits, [u32::MAX, 0]));
        }
        if let Some(which) = at(&reg::OFR) {
            return Some((&mut self.ofr[which], u32::MAX, BOTH));
        }
        if let Some(which) = at(&reg::AWDCR) {
            return Some((&mut self.awdcr[which], 0xF_FFFF, BOTH));
        }
        if let Some(which) = at(&reg::LTR) {
            return Some((&mut self.ltr[which], THRESHOLD, [0; 2]));
        }
        if let Some(which) = at(&reg::HTR) {
            let filter = if which == 0 { AWDFILT1 } else { 0 };
            return Some((&mut self.htr[which], THRESHOLD | filter, [filter; 2]));
        }
        match offset {
            reg::IER => {
                let (regular, injected) = (EOSMP | EOC | EOS | OVR, JEOC | JEOS);
                Some((&mut self.ier, FLAGS, [FLAGS & !injected, FLAGS & !regular]))
            }
            reg::PCSEL => Some((&mut self.pcsel, 0xF_FFFF, BOTH)),
            reg::JSQR => Some((&mut self.jsqr, JSQR_BITS, [0, u32::MAX])),
            reg::GCOMP => Some((&mut self.gcomp, GCOMP | GCOMPCOEFF, [u32::MAX, 0])),
            _ => None,
        }
    }

    fn register_write(
        &mut self,
        offset: u32,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        if let Some((&mut old, bits, locked)) = self.setting(offset) {
            if value & !bits != 0 {
                return refused(RESERVED);
            }
            self.change_check([old, value], locked)?;
            *self.setting(offset).expect("it is one").0 = value;
            for which in 0..3 {
                // Section 33.4.29: "the watchdog function is masked for this
                // conversion".
                if [reg::LTR[which], reg::HTR[which]].contains(&offset) {
                    self.masked[which] = self.job.is_some();
                }
            }
            return Ok(());
        }
        match offset {
            reg::ISR => self.isr_write(value, cx)?,
            reg::CR => self.cr_write(value, cx)?,
            reg::CFGR1 => self.cfgr1_write(value, cx)?,
            reg::CFGR2 => self.cfgr2_write(value)?,
            reg::DIFSEL => {
                self.disabled_check()?;
                if value & !DIFFERENTIAL != 0 {
                    return refused("a differential channel of ADC1 whose negative input is VSSA");
                }
                self.difsel = value;
            }
            reg::CALFACT => self.calfact_write(value)?,
            reg::CALFACT2 => self.calfact2_write(value)?,
            reg::CCR => {
                if value & !CCR_BITS != 0 || Common::is_reserved(value) {
                    return refused(RESERVED);
                }
                self.disabled_check()?;
                self.common.set(value, cx.time());
            }
            // Read-only.
            offset if offset == reg::DR || reg::JDR.contains(&offset) => {}
            offset => return Err(self.names.no_model(offset)),
        }
        Ok(())
    }

    fn register_read(&mut self, offset: u32, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        if let Some((value, ..)) = self.setting(offset) {
            return Ok(*value);
        }
        if let Some(which) = reg::JDR.iter().position(|&at| at == offset) {
            // "It is cleared … by reading the corresponding ADC_JDRy register".
            if self.injected_last.is_some_and(|(_, place, _)| place == which) {
                self.isr &= !JEOC;
            }
            return Ok(defined(self.jdr[which], cx));
        }
        Ok(match offset {
            reg::ISR => {
                self.has_waited |= self.is_regulated;
                self.isr | if self.is_regulated { LDORDY } else { 0 }
            }
            reg::CR => self.cr(),
            reg::CFGR1 => self.cfgr1,
            reg::CFGR2 => self.cfgr2,
            reg::DR => self.result_take(cx)?,
            reg::DIFSEL => self.difsel,
            reg::CALFACT => self.calfact,
            reg::CALFACT2 => self.calfact2_read()?,
            reg::CCR => self.common.ccr,
            offset => return Err(self.names.no_model(offset)),
        })
    }

    fn access_check(&self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        if !self.gate.is_on(cx) {
            return refused("ADC1 with its clock disabled in RCC_AHB2ENR1");
        }
        if self.wiring.is_none() {
            return refused("ADC1 on a chip without rails");
        }
        Ok(())
    }
}

/// What a data register with `data` reads as.
fn defined(data: Option<u32>, cx: &mut BusCx) -> u32 {
    if data.is_none() {
        let by = "ADC1's result of a conversion of an unknown voltage";
        cx.report(Finding::undefined_register(cx.time(), by));
    }
    data.unwrap_or(0)
}

impl MemoryMapped for Regs {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.access_check(cx)?;
        self.catch_up(cx)?;
        let offset = (addr & !3) - self.base;
        let word = self.noting(cx.cycle, |regs| regs.register_read(offset, cx))?;
        self.catch_up(cx)?;
        let (mask, shift) = lanes(addr, size);
        Ok((word & mask) >> shift)
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.access_check(cx)?;
        if size != Size::Word {
            return refused("a byte or half-word write to an ADC1 register");
        }
        self.catch_up(cx)?;
        let offset = addr - self.base;
        self.noting(cx.cycle, |regs| regs.register_write(offset, value, cx))?;
        self.catch_up(cx)?;
        Ok(())
    }
}

impl Registers for Regs {
    fn interrupts(&self, cycle: u64) -> u64 {
        let requested =
            if cycle > self.changed_at { self.interrupts_now() } else { self.interrupted_before };
        if requested { 1 << self.irq } else { 0 }
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        // Standby and Shutdown reset it.
        let is_stop = mode.is_some() && cx.shared::<Shared>().standby.is_none();
        if is_stop && (self.enabled || self.calibrated_at.is_some()) {
            return undefined(
                "Stop mode with ADC1 enabled or calibrating, in which it has no function",
            );
        }
        Ok(false)
    }

    fn reset_alone(&mut self, initial: &Self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        let shared = cx.shared_mut::<Shared>();
        shared.gates.hold_set(self.gate, Hold::Idle);
        shared.u5.counted.user_remove(self.gate);
        let requested = self.requested;
        for triggers in self.triggers.as_flattened_mut() {
            triggers.select(None, cx)?;
        }
        self.clone_from(initial);
        self.requested = requested;
        if self.wiring.is_some() {
            self.wiring().outs.reset(cx);
            self.request_drive(cx);
        }
        Ok(())
    }
}

#[cfg(test)]
pub(super) mod tests;
