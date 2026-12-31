//! The EXTI of the STM32U5: RM0456 rev 7 chapter 23, as on the STM32U535 and
//! U545.
//!
//! It works as that of the STM32C0 and G0: see [`super`]. Each GPIO line has an
//! interrupt of its own, and EXTI_EXTICRx selects ports A to H. All lines are
//! configurable, and masked after reset (section 23.6.10). Line 16 is the PVD's
//! and lines 19 to 22 are the supply monitors', which share PVD_PVM (tables 186
//! and 189): see `pwr::u5::monitor`. Line 17 is the output of COMP1.
//! Line 24 is LSECSS, a failure of the LSE that its clock security system
//! finds. Line 25 is the IWDG's early interrupt, and requests the IWDG's vector
//! as the IWDG does.
//!
//! Without TrustZone, every access is a nonsecure one, so that EXTI_SECCFGR1
//! and EXTI_LOCKR read 0 and ignore writes (sections 23.6.6 and 23.6.9).
//!
//! Not modelled, and a fault: the edges of line 20, the monitor of VDDIO2, and
//! line 23, whose sources have no model; a software trigger of line 23; and a
//! privileged line (EXTI_PRIVCFGR1), as peripherals do not see the privilege of
//! an access.
// TODO: measure on hardware what the TODO of the C0's EXTI lists.

use super::f3::WithoutModel;
use super::{PVD_LINE, Traits, add_with, reg};
use crate::comp::COMP1;
use crate::iwdg::u5::EARLY;
use crate::pwr::u5::monitor::{PVD_OUT, VDDA1_READY, VDDA2_READY, VDDUSB_READY};
use crate::rcc::u5::css::LSE_FAILURE;
use crate::{Context, Description, ModelledRegister, PeripheralDescription};

/// The registers of EXTI, with the reset values of section 23.6.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "RTSR1", offset: reg::RTSR1, reset: Some(0) },
    ModelledRegister { name: "FTSR1", offset: reg::FTSR1, reset: Some(0) },
    ModelledRegister { name: "SWIER1", offset: reg::SWIER1, reset: Some(0) },
    ModelledRegister { name: "RPR1", offset: reg::RPR1, reset: Some(0) },
    ModelledRegister { name: "FPR1", offset: reg::FPR1, reset: Some(0) },
    ModelledRegister { name: "SECCFGR1", offset: reg::SECCFGR1, reset: Some(0) },
    ModelledRegister { name: "PRIVCFGR1", offset: reg::PRIVCFGR1, reset: Some(0) },
    ModelledRegister { name: "EXTICR1", offset: reg::EXTICR1, reset: Some(0) },
    ModelledRegister { name: "EXTICR2", offset: reg::EXTICR1 + 4, reset: Some(0) },
    ModelledRegister { name: "EXTICR3", offset: reg::EXTICR1 + 8, reset: Some(0) },
    ModelledRegister { name: "EXTICR4", offset: reg::EXTICR4, reset: Some(0) },
    ModelledRegister { name: "LOCKR", offset: reg::LOCKR, reset: Some(0) },
    ModelledRegister { name: "IMR1", offset: reg::IMR1, reset: Some(0) },
    ModelledRegister { name: "EMR1", offset: reg::EMR1, reset: Some(0) },
];

/// The interrupts of EXTI's that it does not request itself: they are beyond
/// the 64 lines of a peripheral.
pub const UNRAISED: &[&str] = &["COMP", "LSECSS"];

/// The line of COMP1's output. Table 189.
const COMP_LINE: usize = 17;

/// The line of the LSE's clock security system. Table 189.
const LSECSS_LINE: usize = 24;

/// The line of the IWDG's early interrupt. Table 189.
const IWDG_LINE: usize = 25;

/// The lines of the voltage monitors of VDDUSB, VDDIO2 and VDDA. Table 189.
const MONITOR_LINES: u32 = 0b1111 << 19;
/// The line of the monitor of VDDIO2 among them, which the U545 has no pin for.
const VDDIO2_LINE: usize = 20;

/// The line of the MSI's PLL, MSI_PLL_UNLOCK. Table 189.
// TODO: vector 125 is for it too. The model's MSI never loses the LSE's pulses
// but with a failure.
const MSI_PLL_LINE: u32 = 1 << 23;

const TRAITS: Traits = Traits {
    // Table 186.
    groups: &[
        ("PVD_PVM", PVD_LINE | MONITOR_LINES),
        ("EXTI0", 1 << 0),
        ("EXTI1", 1 << 1),
        ("EXTI2", 1 << 2),
        ("EXTI3", 1 << 3),
        ("EXTI4", 1 << 4),
        ("EXTI5", 1 << 5),
        ("EXTI6", 1 << 6),
        ("EXTI7", 1 << 7),
        ("EXTI8", 1 << 8),
        ("EXTI9", 1 << 9),
        ("EXTI10", 1 << 10),
        ("EXTI11", 1 << 11),
        ("EXTI12", 1 << 12),
        ("EXTI13", 1 << 13),
        ("EXTI14", 1 << 14),
        ("EXTI15", 1 << 15),
        ("COMP", 1 << COMP_LINE),
        ("LSECSS", 1 << LSECSS_LINE),
        ("IWDG", 1 << IWDG_LINE),
    ],
    without_model: &[
        WithoutModel {
            lines: MSI_PLL_LINE as u64,
            edge: "an edge of the MSI's PLL losing its lock, on EXTI line 23",
            trigger: Some(
                "a software trigger of EXTI line 23, whose vector the model does not request",
            ),
        },
        WithoutModel {
            lines: 1 << VDDIO2_LINE,
            edge: "an edge of the monitor of VDDIO2, on EXTI line 20",
            trigger: None,
        },
    ],
    imr_reset: 0,
    event_lines: 0,
    signals: &[
        (PVD_LINE.trailing_zeros() as usize, PVD_OUT),
        (COMP_LINE, COMP1),
        (19, VDDUSB_READY),
        (21, VDDA1_READY),
        (22, VDDA2_READY),
        (LSECSS_LINE, LSE_FAILURE),
        (IWDG_LINE, EARLY),
    ],
    port,
};

/// Section 23.6.8: 0x00 to 0x07 select ports A to H. Ports I and J at 0x08 and
/// 0x09 are those of larger chips of the series.
fn port(value: u32) -> Option<char> {
    (value < 8).then(|| char::from(b'A' + value as u8))
}

/// Add EXTI.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(&TRAITS, description, chip, cx);
}

#[cfg(test)]
mod tests;
