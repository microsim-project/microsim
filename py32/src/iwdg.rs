//! The independent watchdog, IWDG: PY32F030 Reference Manual V1.6 chapter 22.
//!
//! The STM32's (see [`microsim_stm32::iwdg`]) without its window. The option
//! IWDG_SW = 0 starts it at reset (section 22.3.2).
//!
//! The PY32F002B-C has the option IWDG_STOP, which at 0 freezes the counter in
//! Stop mode (PY32F002B-C Reference Manual V1.0 section 4.8.6), and so has the
//! PY32F040 (PY32F040 Reference Manual V0.2 section 4.7.6). Without it the
//! watchdog runs on there.
//!
//! The PY32L090's can interrupt instead: PY32L090 Reference Manual (Chinese)
//! V0.2 chapter 25. With IER set in IWDG_ICR, the counter goes back to IWDG_RLR
//! as it reaches IWDG_ICNTR, and sets IF. That wakes the chip from Stop mode
//! through line 29 of EXTI (section 10.2.4.3). A counter that starts at or
//! below IWDG_ICNTR goes past it, and its end is then a fault, as the manual
//! does not say whether it resets the chip. In Standby mode, whose end a reset
//! by the watchdog is, IER set is a fault too. The LSE as its clock is refused
//! by RCC.
// TODO: check on hardware at which count IF is set and the counter reloads.
// TODO: measure on hardware: how long the updates of IWDG_PR and IWDG_RLR
// take, on which the manual gives nothing. Puya's HAL has "5 RC LSI divided by
// prescaler clock", as on the STM32.

use microsim_stm32::iwdg::{REGISTERS as STM32, Updates, add_with, early_interrupt_add, reg};
use microsim_stm32::{Context, ModelledRegister, PeripheralDescription};

use crate::Description;

/// The registers of the IWDG: section 22.4. The last of the STM32's is
/// IWDG_WINR.
pub const REGISTERS: &[ModelledRegister] = STM32.split_at(4).0;

/// The registers of the PY32L090's: PY32L090 Reference Manual (Chinese) V0.2
/// section 25.4.
pub const L090_REGISTERS: &[ModelledRegister] = &[
    STM32[0],
    STM32[1],
    STM32[2],
    STM32[3],
    ModelledRegister { name: "ICNTR", offset: reg::ICNTR, reset: Some(0) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
];

/// Add the PY32L090's IWDG.
pub fn l090_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    early_interrupt_add(description, cx, Updates::CounterSteps, 29);
}

/// Add the IWDG.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, cx, false, Updates::CounterSteps);
}

#[cfg(test)]
mod tests;
