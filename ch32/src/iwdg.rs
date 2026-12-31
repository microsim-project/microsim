//! The independent watchdog, IWDG: reference manual V1.9 chapter 4.
//!
//! The STM32's (see [`microsim_stm32::iwdg`]) without a window, under other
//! register names. The option IWDGSW = 0 starts it at reset (table 16-4).
//!
//! Firmware sets IWDG_PSCR and IWDG_RLDR before it starts the watchdog with
//! 0xCCCC in IWDG_CTLR, as section 4.2.1 has it. Both updates then wait for the
//! LSI, with PVU and RVU set, and the counter starts from 0xFFF. If 0xAAAA was
//! written before, as WCH's examples do, the counter starts from what IWDG_RLDR
//! was last given before it.
// TODO: measure on hardware: from what the counter starts, with 0xAAAA before
// 0xCCCC and without. Section 4.3.1 only has 0xAAAA load IWDG_RLDR into the
// counter. And how long the updates take, which section 4.3.4 gives as "up to 5
// LSI cycles", and whether they wait for the watchdog to start.

use microsim_stm32::iwdg::{Updates, early_add, reg};
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

/// The registers of table 4-1.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTLR", offset: reg::KR, reset: Some(0) },
    ModelledRegister { name: "PSCR", offset: reg::PR, reset: Some(0) },
    ModelledRegister { name: "RLDR", offset: reg::RLR, reset: Some(0xFFF) },
    ModelledRegister { name: "STATR", offset: reg::SR, reset: Some(0) },
];

/// Add the IWDG.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    early_add(description, cx, Updates::Lsi(5));
}

#[cfg(test)]
mod tests;
