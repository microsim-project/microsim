//! EXTI, the external interrupts and events: reference manual V1.9 section 6.4
//! and 6.5.1.
//!
//! It works as the EXTI of the STM32F3 does, whose model it is: see
//! [`microsim_stm32::exti::f3`]. Figure 6-1 has the interrupt enable before the
//! flag, as there, so that an edge of a line that EXTI_INTENR has off sets no
//! flag in EXTI_INTFR.
//!
//! Lines 0 to 7 are pins, which take their ports from AFIO_EXTICR, and share
//! the interrupt EXTI7_0 (table 6-1).
// TODO: check on hardware, where the manual is silent: that clearing a flag in
// EXTI_INTFR clears the line's bit in EXTI_SWIEVR, as on an STM32, and that a
// second write of 1 to a bit of EXTI_SWIEVR has no effect before that.
//!
//! Not modelled, and a fault: lines 8 and 9, of the PVD and of the automatic
//! wake-up, which are PWR's, accesses other than words, and reserved bits.

use microsim_stm32::exti::f3::{Traits, WithoutModel, add_with, reg};
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

/// The registers the model implements.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "INTENR", offset: reg::IMR1, reset: Some(0) },
    ModelledRegister { name: "EVENR", offset: reg::EMR1, reset: Some(0) },
    ModelledRegister { name: "RTENR", offset: reg::RTSR1, reset: Some(0) },
    ModelledRegister { name: "FTENR", offset: reg::FTSR1, reset: Some(0) },
    ModelledRegister { name: "SWIEVR", offset: reg::SWIER1, reset: Some(0) },
    // "0x0000XXXX". It is 0 here.
    ModelledRegister { name: "INTFR", offset: reg::PR1, reset: None },
];

const TRAITS: Traits = Traits {
    names: [
        [Some("INTENR"), None],
        [Some("EVENR"), None],
        [Some("RTENR"), None],
        [Some("FTENR"), None],
        [Some("SWIEVR"), None],
        [Some("INTFR"), None],
    ],
    reserved: [
        "a reserved bit of EXTI_INTENR",
        "a reserved bit of EXTI_EVENR",
        "a reserved bit of EXTI_RTENR",
        "a reserved bit of EXTI_FTENR",
        "a reserved bit of EXTI_SWIEVR",
        "a reserved bit of EXTI_INTFR",
    ],
    imr: 0,
    groups: &[("EXTI7_0", 0xFF)],
    without_model: &[WithoutModel {
        // Table 6-2.
        lines: 0b11 << 8,
        edge: "an edge of the PVD's output or of the wake-up timer, on EXTI lines 8 and 9",
        trigger: Some("a software trigger of EXTI line 8 or 9, whose vectors PWR has"),
    }],
    signals: &[],
    port,
    narrow: false,
};

/// The port that a value of AFIO_EXTICR selects. Section 7.3.2.2.
fn port(value: u32, _: usize) -> Option<char> {
    match value {
        0b00 => Some('A'),
        0b10 => Some('C'),
        0b11 => Some('D'),
        _ => None,
    }
}

/// Add EXTI.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&TRAITS, description, cx);
}

#[cfg(test)]
mod tests;
