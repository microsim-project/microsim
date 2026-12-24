//! DBGMCU, the MCU debug component of the STM32F4: RM0383 rev 4 sections 23.6.1
//! and 23.16. It is that of the STM32C0 but for what follows.
//!
//! It is on the core's private peripheral bus, at 0xE004_2000, so only
//! privileged code reaches it. It has no clock enable.
//!
//! DBGMCU_CR has DBG_SLEEP, which keeps HCLK running for a debugger in Sleep
//! mode. The model never stops it there, so the bit is kept, and changes
//! nothing. TRACE_IOEN would give pins to the trace port, and is a fault.
//! TRACE_MODE does nothing without it.
// Not modelled: by ES0287 rev 6 section 2.2.3 the core may run instructions
// after a WFI or WFE that it should not reach, with DBG_SLEEP set, the prefetch
// off, wait states, and the instruction at a multiple of 4.

use super::{
    Bits, DBG_IWDG_STOP, DBG_RTC_STOP, DBG_STANDBY, DBG_STOP, DBG_TIM2_STOP, DBG_TIM3_STOP,
    DBG_TIM4_STOP, DBG_WWDG_STOP, Wording, reg,
};
use crate::{Context, Description, ModelledRegister, PeripheralDescription};

// DBGMCU_CR, section 23.16.3.
pub const DBG_SLEEP: u32 = 1 << 0;
pub const TRACE_IOEN: u32 = 1 << 5;
pub const TRACE_MODE: u32 = 0b11 << 6;

// DBGMCU_APB1_FZ, section 23.16.4.
pub const DBG_TIM5_STOP: u32 = 1 << 3;
/// Those of I2C1 to I2C3.
pub const DBG_I2C_SMBUS_TIMEOUT: u32 = 0b111 << 21;

// DBGMCU_APB2_FZ, section 23.16.5.
pub const DBG_TIM1_STOP: u32 = 1 << 0;
/// Those of TIM9 to TIM11.
pub const DBG_TIM9_TO_11_STOP: u32 = 0b111 << 16;

/// The registers of DBGMCU. DBGMCU_IDCODE's value is the device's.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "IDCODE", offset: reg::IDCODE, reset: None },
    ModelledRegister { name: "CR", offset: reg::CR, reset: Some(0) },
    ModelledRegister { name: "APB1_FZ", offset: reg::APB_FZ1, reset: Some(0) },
    ModelledRegister { name: "APB2_FZ", offset: reg::APB_FZ2, reset: Some(0) },
];

const BITS: Bits = Bits {
    cr: DBG_SLEEP | DBG_STOP | DBG_STANDBY | TRACE_IOEN | TRACE_MODE,
    fz: [
        DBG_TIM2_STOP
            | DBG_TIM3_STOP
            | DBG_TIM4_STOP
            | DBG_TIM5_STOP
            | DBG_RTC_STOP
            | DBG_WWDG_STOP
            | DBG_IWDG_STOP
            | DBG_I2C_SMBUS_TIMEOUT,
        DBG_TIM1_STOP | DBG_TIM9_TO_11_STOP,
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
    let idcode = Some(register.reset.value);
    super::add_worded(description, cx, BITS, idcode, &WORDING);
}
