//! The PY32L090's tamper unit with its backup registers, TAMP: PY32L090
//! Reference Manual (Chinese) V0.2 chapter 28, cited here as RM.
//!
//! The model is the STM32G0's, [`microsim_stm32::tamp`], with eight backup
//! registers, one tamper input and one internal tamper, the overflow of the
//! RTC's calendar. That is off after reset (section 28.6.1).
//!
//! TAMP_IN is on PA8, which TAMP has whatever the GPIO's setup while TAMP1E is
//! set. In edge detection, an input already at its active level as TAMP1E is
//! set is a tamper event too: sections 28.3.4.5 and 28.6.2, the latter for both
//! edges. TAMP1F rises at once.
//!
//! With TAMPFLT, the input is sampled at TAMPFREQ's rate, and TAMP1F rises with
//! the last of the samples that TAMPFLT asks for: section 28.3.4.2 has the
//! delay as the cycles of RTCCLK that TAMPFLT sets, and no more. TAMP has no
//! pull-up for the pin. With RTC_CR's TAMPTS, TAMP1F rises with TSF (section
//! 28.3.4.4), at the third tick of ck_apre after the event.
// TODO: measure on hardware: when the first sample is taken (the model: 30
// edges of RTCCLK after TAMP1E is set, as on the STM32G0), and the delay of
// TAMP1F.
//!
//! A tamper flag erases the backup registers and holds them at 0, unless
//! TAMP1NOER is set (section 28.6.8). So does the flash as its read protection
//! is taken back (section 28.3.4.1). They keep their values through a system
//! reset and Standby mode, and BDRST and a power-on reset them.
//!
//! The registers take writes only with PWR_CR1's DBP (section 28.3.3). The
//! interrupt shares the RTC's vector, and wakes the chip from Stop mode through
//! EXTI's line 21, and from Standby mode through PWR.
//!
//! Not modelled, and a fault: TAMP1MSK in edge detection, for which the manual
//! gives no time in which the input is blind, TAMP_IN while an output of the
//! RTC has PA8, and the timestamp of the calendar's overflow.

use microsim_stm32::tamp::{self, Layout, input, reg};
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

/// TAMP1E, TAMP1IE, TAMP1F, TAMP1MF and CTAMP1F, and ITAMP1's: section 28.6.
pub const TAMP1: u32 = 1 << 0;
pub const ITAMP1: u32 = 1 << 16;
/// TAMPFREQ and TAMPFLT, section 28.6.3.
const FLTCR_BITS: u32 = 0x1F;

/// The registers, with their reset values after a backup domain reset.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "FLTCR", offset: reg::FLTCR, reset: Some(0) },
    ModelledRegister { name: "IER", offset: reg::IER, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(0) },
    ModelledRegister { name: "MISR", offset: reg::MISR, reset: Some(0) },
    ModelledRegister { name: "SCR", offset: reg::SCR, reset: Some(0) },
    ModelledRegister { name: "BKP0R", offset: reg::BKP0R, reset: Some(0) },
    ModelledRegister { name: "BKP1R", offset: reg::BKP0R + 4, reset: Some(0) },
    ModelledRegister { name: "BKP2R", offset: reg::BKP0R + 8, reset: Some(0) },
    ModelledRegister { name: "BKP3R", offset: reg::BKP0R + 12, reset: Some(0) },
    ModelledRegister { name: "BKP4R", offset: reg::BKP0R + 16, reset: Some(0) },
    ModelledRegister { name: "BKP5R", offset: reg::BKP0R + 20, reset: Some(0) },
    ModelledRegister { name: "BKP6R", offset: reg::BKP0R + 24, reset: Some(0) },
    ModelledRegister { name: "BKP7R", offset: reg::BKP0R + 28, reset: Some(0) },
];

const LAYOUT: Layout = Layout {
    inputs: TAMP1,
    internal: ITAMP1,
    overflow: ITAMP1,
    cr1_reset: 0,
    fltcr_bits: FLTCR_BITS,
    // Section 28.6.3: no pull-up on TAMP_IN.
    fltcr_fixed: input::TAMPPUDIS,
    at_enable: true,
    at_sample: true,
    // RM section 10.2.4.3.
    line: (
        21,
        "Stop mode with an interrupt of TAMP on and its line 21 masked in EXTI_IMR and EXTI_EMR, \
         so that it does not wake the chip",
    ),
};

/// Add TAMP.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    tamp::add_with(&LAYOUT, description, chip, cx);
}

#[cfg(test)]
mod tests;
