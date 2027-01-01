//! The MCU debug component, DBG: PY32F030 Reference Manual V1.6 section 28.9.
//!
//! The STM32's (see [`microsim_stm32::dbg`]), with the freeze bits of the
//! PY32F030's peripherals. The manual gives every bit of DBG_IDCODE as "TBD",
//! so reading it is a fault.
// TODO: read DBG_IDCODE on hardware.
//!
//! The PY32F002B-C's is 0x2020_0061 (PY32F002B-C Reference Manual V1.0 section
//! 22.9.1).
//!
//! The PY32F040's DBG_IDCODE has no value in its manual either, and it has more
//! freeze bits (PY32F040 Reference Manual V0.2 section 31.9). DBG_SLEEP, which
//! keeps HCLK running for a debugger while the core sleeps, changes nothing.
//!
//! The PY32F040-E's has the same bits, and its DBG_IDCODE is 0x0618_8061
//! (PY32F040-E Reference Manual V0.2 section 32.9.1).
//!
//! The PY32F031's DBG_IDCODE has no value in its manual, and it has a freeze
//! bit for TIM2 where the PY32F030 has one for TIM3 (PY32F031 Reference Manual
//! V0.6 section 32.9).
//!
//! Nor has the PY32F032's. Its bit for TIM1 is in DBG_APB_FZ1 (PY32F032
//! Reference Manual (Chinese) V0.3 section 32.9).
//!
//! The PY32L090's has no value either, and more freeze bits (PY32L090 Reference
//! Manual (Chinese) V0.2 section 35.9).

use microsim_stm32::dbg::{
    Bits, DBG_I2C1_SMBUS_TIMEOUT, DBG_I2C2_SMBUS_TIMEOUT, DBG_IWDG_STOP, DBG_LPTIM1_STOP,
    DBG_LPTIM2_STOP, DBG_RTC_STOP, DBG_STOP, DBG_TIM1_STOP, DBG_TIM2_STOP, DBG_TIM3_STOP,
    DBG_TIM6_STOP, DBG_TIM7_STOP, DBG_TIM14_STOP, DBG_TIM15_STOP, DBG_TIM16_STOP, DBG_TIM17_STOP,
    DBG_WWDG_STOP, add_with,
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

/// PY32F040 Reference Manual V0.2 sections 31.9.2 to 31.9.4. The bit of the
/// I2C2 reads as 0.
///
/// The table of DBG_APB_FZ2 reserves bit 16, which the register's drawing and
/// Puya's header give to TIM15.
const F040_BITS: Bits = Bits {
    cr: DBG_STOP | DBG_SLEEP,
    fz: [
        BITS.fz[0] | DBG_I2C1_SMBUS_TIMEOUT | DBG_TIM7_STOP | DBG_TIM6_STOP | DBG_TIM2_STOP,
        BITS.fz[1] | DBG_TIM15_STOP,
    ],
};
const DBG_SLEEP: u32 = 1 << 0;

/// PY32F031 Reference Manual V0.6 sections 32.9.2 to 32.9.4.
const F031_BITS: Bits = Bits {
    cr: DBG_STOP | DBG_SLEEP,
    fz: [BITS.fz[0] & !DBG_TIM3_STOP | DBG_TIM2_STOP, BITS.fz[1]],
};

/// PY32F032 Reference Manual (Chinese) V0.3 sections 32.9.2 to 32.9.4.
const F032_BITS: Bits = Bits {
    cr: DBG_STOP | DBG_SLEEP,
    fz: [
        BITS.fz[0] | DBG_I2C1_SMBUS_TIMEOUT | F032_TIM1_STOP,
        DBG_TIM17_STOP | DBG_TIM16_STOP | DBG_TIM14_STOP,
    ],
};
const F032_TIM1_STOP: u32 = 1 << 0;

/// PY32L090 Reference Manual (Chinese) V0.2 sections 35.9.2 to 35.9.4.
const L090_BITS: Bits = Bits {
    cr: DBG_STOP | DBG_SLEEP,
    fz: [
        BITS.fz[0]
            | DBG_LPTIM2_STOP
            | DBG_I2C2_SMBUS_TIMEOUT
            | DBG_I2C1_SMBUS_TIMEOUT
            | DBG_TIM7_STOP
            | DBG_TIM6_STOP
            | DBG_TIM2_STOP,
        L090_PWM_STOP | DBG_TIM17_STOP | DBG_TIM16_STOP | DBG_TIM15_STOP | DBG_TIM1_STOP,
    ],
};
const L090_PWM_STOP: u32 = 1 << 19;

/// Add DBG.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, cx, BITS, None);
}

/// DBG_CAN_STOP in DBG_APB_FZ1: PY32F07X Reference Manual V0.2, "Control CAN
/// stop when CPU core is in halt state".
const DBG_CAN_STOP: u32 = 1 << 19;

/// The bits of the PY32F040, or of the PY32F072, which has one for its CAN
/// controller.
fn f040_bits(chip: &Description) -> Bits {
    let mut bits = F040_BITS;
    if chip.peripheral("CAN").is_some() {
        bits.fz[0] |= DBG_CAN_STOP;
    }
    bits
}

/// Add the PY32F040's DBG, or the PY32F072's.
pub fn f040_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    add_with(description, cx, f040_bits(chip), None);
}

/// Add the PY32F031's DBG.
pub fn f031_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, cx, F031_BITS, None);
}

/// Add the PY32F032's DBG.
pub fn f032_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, cx, F032_BITS, None);
}

/// Add the PY32L090's DBG.
pub fn l090_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(description, cx, L090_BITS, None);
}

/// Add the PY32F040-E's DBG, with the DBG_IDCODE of its description.
pub fn f040_e_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    let idcode = description.register("IDCODE").expect("DBG has DBG_IDCODE").reset.value;
    add_with(description, cx, f040_bits(chip), Some(idcode));
}

/// Add the PY32F002B-C's DBG, with the DBG_IDCODE of its description:
/// PY32F002B-C Reference Manual V1.0 sections 22.9.1 to 22.9.4.
pub(crate) fn f002b_c_add(description: &PeripheralDescription, cx: &mut Context) {
    let fz = [DBG_LPTIM1_STOP | DBG_IWDG_STOP, DBG_TIM14_STOP | DBG_TIM1_STOP];
    let idcode = description.register("IDCODE").expect("DBG has DBG_IDCODE").reset.value;
    add_with(description, cx, Bits { cr: DBG_STOP, fz }, Some(idcode));
}

#[cfg(test)]
mod tests;
