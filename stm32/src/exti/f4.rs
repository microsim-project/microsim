//! The EXTI of the STM32F4: RM0383 rev 4 chapter 10, as on the STM32F411xC/E.
//!
//! Its registers and lines work as the STM32F3's, whose model it is: see
//! [`super::f3`]. There is one set of registers, for lines 0 to 18, 21 and 22
//! (section 10.3), and every line has its edges and a pending bit. The GPIO
//! lines take their ports from SYSCFG_EXTICRx: see [`crate::syscfg::f4`].
//!
//! Lines 0 to 4 each have an interrupt, lines 5 to 9 share EXTI9_5, lines 10 to
//! 15 EXTI15_10, and line 16 is the PVD's (table 37).
// TODO: check on hardware what an STM32F303 was measured for: that an edge or a
// software trigger of a masked line sets no pending bit, and that a software
// trigger while the line's bit of EXTI_SWIER is still 1 does nothing.
//!
//! Not modelled, and a fault: accesses narrower than a word, of which section
//! 10.3 says nothing; the edges of lines 16, 17, 18, 21 and 22, whose sources
//! have no model; a software trigger of lines 17, 18, 21 and 22, whose vectors
//! the RTC and USB have; and lines on a port the chip does not have, or on a
//! pin that a crystal oscillator has.

use super::f3::{Traits, WithoutModel, add_with, reg};
use crate::syscfg::f4::port;
use crate::{Context, Description, ModelledRegister, PeripheralDescription};

/// The registers of EXTI, with the reset values of section 10.3.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "IMR", offset: reg::IMR1, reset: Some(0) },
    ModelledRegister { name: "EMR", offset: reg::EMR1, reset: Some(0) },
    ModelledRegister { name: "RTSR", offset: reg::RTSR1, reset: Some(0) },
    ModelledRegister { name: "FTSR", offset: reg::FTSR1, reset: Some(0) },
    ModelledRegister { name: "SWIER", offset: reg::SWIER1, reset: Some(0) },
    ModelledRegister { name: "PR", offset: reg::PR1, reset: Some(0) },
];

/// The line of the PVD's output. Section 10.2.5.
const PVD_LINE: u64 = 1 << 16;

/// The lines of the RTC's alarm, USB's wake-up, the RTC's tamper and timestamp,
/// and its wake-up timer, whose vectors those peripherals have. Section 10.2.5.
const FOREIGN_LINES: u64 = 0b11 << 17 | 0b11 << 21;

const TRAITS: Traits = Traits {
    names: [
        [Some("IMR"), None],
        [Some("EMR"), None],
        [Some("RTSR"), None],
        [Some("FTSR"), None],
        [Some("SWIER"), None],
        [Some("PR"), None],
    ],
    reserved: [
        "a reserved bit of EXTI_IMR",
        "a reserved bit of EXTI_EMR",
        "a reserved bit of EXTI_RTSR",
        "a reserved bit of EXTI_FTSR",
        "a reserved bit of EXTI_SWIER",
        "a reserved bit of EXTI_PR",
    ],
    imr: 0,
    // Table 37.
    groups: &[
        ("PVD", PVD_LINE),
        ("EXTI0", 1 << 0),
        ("EXTI1", 1 << 1),
        ("EXTI2", 1 << 2),
        ("EXTI3", 1 << 3),
        ("EXTI4", 1 << 4),
        ("EXTI9_5", 0b1_1111 << 5),
        ("EXTI15_10", 0b11_1111 << 10),
    ],
    without_model: &[
        WithoutModel {
            lines: PVD_LINE,
            edge: "an edge of the PVD's output, on EXTI line 16",
            trigger: None,
        },
        WithoutModel {
            lines: FOREIGN_LINES,
            edge: "an edge of the RTC's or USB's, on EXTI lines 17, 18, 21 and 22",
            trigger: Some(
                "a software trigger of EXTI lines 17, 18, 21 and 22, whose vectors the RTC and \
                 USB have",
            ),
        },
    ],
    signals: &[],
    port,
};

/// Add EXTI.
pub fn add(description: &PeripheralDescription, _chip: &Description, cx: &mut Context) {
    add_with(&TRAITS, description, cx);
}

#[cfg(test)]
mod tests;
