//! DBGMCU, the MCU debug component of the STM32F3: RM0316 rev 10 sections
//! 33.6.1 and 33.16. It is that of the STM32C0 but for what follows.
//!
//! It is on the core's private peripheral bus, at 0xE004_2000, so only
//! privileged code reaches it. It has no clock enable. DBGMCU_IDCODE reads
//! DEV_ID 0x446 and the REV_ID of the revision that
//! [`Config::revision`](crate::Config::revision) chooses.
//!
//! DBGMCU_CR has DBG_SLEEP, which keeps HCLK running for a debugger in Sleep
//! mode. The model never stops it there, so the bit is kept, and changes
//! nothing. TRACE_IOEN would give pins to the trace port, and is a fault.
//! TRACE_MODE does nothing without it.

use super::{
    Bits, DBG_I2C1_SMBUS_TIMEOUT, DBG_I2C2_SMBUS_TIMEOUT, DBG_IWDG_STOP, DBG_RTC_STOP, DBG_STANDBY,
    DBG_STOP, DBG_TIM2_STOP, DBG_TIM3_STOP, DBG_TIM4_STOP, DBG_TIM6_STOP, DBG_TIM7_STOP,
    DBG_WWDG_STOP, REV_ID, Wording, reg,
};
use crate::{Context, Description, ModelledRegister, PeripheralDescription};

// DBGMCU_CR, section 33.16.3.
pub const DBG_SLEEP: u32 = 1 << 0;
pub const TRACE_IOEN: u32 = 1 << 5;
pub const TRACE_MODE: u32 = 0b11 << 6;

// DBGMCU_APB1_FZ, section 33.16.4.
pub const DBG_CAN_STOP: u32 = 1 << 25;
pub const DBG_I2C3_SMBUS_TIMEOUT: u32 = 1 << 30;

// DBGMCU_APB2_FZ, section 33.16.5.
pub const DBG_TIM1_STOP: u32 = 1 << 0;
pub const DBG_TIM8_STOP: u32 = 1 << 1;
pub const DBG_TIM15_STOP: u32 = 1 << 2;
pub const DBG_TIM16_STOP: u32 = 1 << 3;
pub const DBG_TIM17_STOP: u32 = 1 << 4;
pub const DBG_TIM20_STOP: u32 = 1 << 5;

/// The registers of DBGMCU. DBGMCU_IDCODE's value is the device's.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "IDCODE", offset: reg::IDCODE, reset: None },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "APB1_FZ", offset: reg::APB_FZ1, reset: Some(0) },
    ModelledRegister { name: "APB2_FZ", offset: reg::APB_FZ2, reset: Some(0) },
];

// Section 33.16.4 has TIM4's and I2C2's bits on the STM32F303xB/C/D/E in the
// notes of its figure, and on the STM32F303xB/C alone in the text. The
// F303xD/E has both peripherals, so the model follows the figure.
const BITS: Bits = Bits {
    cr: DBG_SLEEP | DBG_STOP | DBG_STANDBY | TRACE_IOEN | TRACE_MODE,
    fz: [
        DBG_TIM2_STOP
            | DBG_TIM3_STOP
            | DBG_TIM4_STOP
            | DBG_TIM6_STOP
            | DBG_TIM7_STOP
            | DBG_RTC_STOP
            | DBG_WWDG_STOP
            | DBG_IWDG_STOP
            | DBG_I2C1_SMBUS_TIMEOUT
            | DBG_I2C2_SMBUS_TIMEOUT
            | DBG_CAN_STOP
            | DBG_I2C3_SMBUS_TIMEOUT,
        DBG_TIM1_STOP
            | DBG_TIM8_STOP
            | DBG_TIM15_STOP
            | DBG_TIM16_STOP
            | DBG_TIM17_STOP
            | DBG_TIM20_STOP,
    ],
};

const WORDING: Wording = Wording {
    narrow: "an access to DBGMCU narrower than a word",
    cr: "a reserved bit of DBGMCU_CR",
    fz: ["a reserved bit of DBGMCU_APB1_FZ", "a reserved bit of DBGMCU_APB2_FZ"],
    trace: (TRACE_IOEN, "the trace port's pins, with DBGMCU_CR's TRACE_IOEN"),
};

/// Add DBGMCU.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let register = description.register("IDCODE").expect("DBGMCU has DBGMCU_IDCODE");
    let mut idcode = register.reset.value;
    if let Some(revision) = &cx.revision {
        idcode = revision.number << REV_ID | idcode & 0xFFFF;
    }
    super::add_worded(description, cx, BITS, Some(idcode), &WORDING);
}
