//! The MCU debug component, DBG: PY32F030 Reference Manual V1.6 section 28.9.
//!
//! The STM32's (see [`microsim_stm32::dbg`]), with the freeze bits of the
//! PY32F030's peripherals. The manual gives every bit of DBG_IDCODE as "TBD",
//! so reading it is a fault.
// TODO: read DBG_IDCODE on hardware.

use microsim_stm32::dbg::{
    Bits, DBG_IWDG_STOP, DBG_LPTIM1_STOP, DBG_RTC_STOP, DBG_STOP, DBG_TIM1_STOP, DBG_TIM3_STOP,
    DBG_TIM14_STOP, DBG_TIM16_STOP, DBG_TIM17_STOP, DBG_WWDG_STOP, add_with,
};
use microsim_stm32::{Context, PeripheralDescription};

use crate::Description;

/// Sections 28.9.2 to 28.9.4.
const BITS: Bits = Bits {
    cr: DBG_STOP,
    fz: [
        DBG_LPTIM1_STOP | DBG_IWDG_STOP | DBG_WWDG_STOP | DBG_RTC_STOP | DBG_TIM3_STOP,
        DBG_TIM17_STOP | DBG_TIM16_STOP | DBG_TIM14_STOP | DBG_TIM1_STOP,
    ],
};

/// Add DBG.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, cx, BITS, None);
}

#[cfg(test)]
mod tests;
