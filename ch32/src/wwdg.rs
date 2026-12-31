//! The window watchdog, WWDG: reference manual V1.9 chapter 5.
//!
//! The STM32's (see [`microsim_stm32::wwdg`]), under other register names and
//! with WDGTB in two bits of WWDG_CFGR. It counts HCLK.
//!
//! Stopping its clock in RCC_APB1PCENR after the first access is a fault,
//! unless RCC_APB1PRSTR resets it first.
// TODO: section 5.2.1 has the count "suspend" without its clock. Measure on
// hardware what that does to the prescaler.

use microsim_stm32::wwdg::{F3_WDGTB, add_with, reg};
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

/// The registers of table 5-1.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTLR", offset: reg::CR, reset: Some(0x7F) },
    ModelledRegister { name: "CFGR", offset: reg::CFR, reset: Some(0x7F) },
    ModelledRegister { name: "STATR", offset: reg::SR, reset: Some(0) },
];

/// Add the WWDG. Its WDGTB, section 5.3.2, is where the STM32F3 has it.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, cx, F3_WDGTB);
}

#[cfg(test)]
mod tests;
