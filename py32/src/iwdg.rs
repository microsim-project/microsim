//! The independent watchdog, IWDG: PY32F030 Reference Manual V1.6 chapter 22.
//!
//! The STM32's (see [`microsim_stm32::iwdg`]) without its window. The option
//! IWDG_SW = 0 starts it at reset (section 22.3.2).
//!
//! The PY32F002B-C has the option IWDG_STOP, which at 0 freezes the counter in
//! Stop mode (PY32F002B-C Reference Manual V1.0 section 4.8.6), and so has the
//! PY32F040 (PY32F040 Reference Manual V0.2 section 4.7.6). Without it the
//! watchdog runs on there.
// TODO: measure on hardware: how long the updates of IWDG_PR and IWDG_RLR
// take, on which the manual gives nothing. Puya's HAL has "5 RC LSI divided by
// prescaler clock", as on the STM32.

use microsim_stm32::iwdg::{REGISTERS as STM32, Updates, add_with};
use microsim_stm32::{Context, ModelledRegister, PeripheralDescription};

use crate::Description;

/// The registers of the IWDG: section 22.4. The last of the STM32's is
/// IWDG_WINR.
pub const REGISTERS: &[ModelledRegister] = STM32.split_at(4).0;

/// Add the IWDG.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, cx, false, Updates::CounterSteps);
}

#[cfg(test)]
mod tests;
