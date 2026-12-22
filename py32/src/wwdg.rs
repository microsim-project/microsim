//! The window watchdog, WWDG: PY32F030 Reference Manual V1.6 chapter 23.
//!
//! The STM32's (see [`microsim_stm32::wwdg`]), with WDGTB in two bits of
//! WWDG_CFR of its own.
//!
//! The option WWDG_SW has to be as shipped, a software watchdog.
// TODO: measure on hardware what a hardware watchdog, WWDG_SW = 0, counts
// from. Section 23.3.2 has it "usually enabled after reset", and section
// 8.6.15 has a system reset clear WWDGEN, its clock.

use microsim_stm32::wwdg::add_with;
use microsim_stm32::{Context, PeripheralDescription};

use crate::Description;

/// WDGTB in WWDG_CFR: section 23.4.2.
pub const WDGTB: u32 = 0b11 << 7;

/// Add the WWDG.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, cx, WDGTB);
}

#[cfg(test)]
mod tests;
