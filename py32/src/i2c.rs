//! I2C, the I²C interface: PY32F030 Reference Manual V1.6 chapter 25.
//!
//! The registers are laid out as the STM32F1's, with two status registers. The
//! model is [`microsim_stm32::i2c::f4`], with the [`Traits`] of Puya's I2C.
//!
//! The PY32F040's has 10-bit addresses and a second one of its own as well:
//! PY32F040 Reference Manual V0.2 chapter 28, cited as "F040 RM".

pub use microsim_stm32::i2c::f4::*;
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

use crate::dma;

/// Bit 14 of the PY32F040's I2C_OAR1, which is reserved and 1 after reset.
const OAR1_RESET: u32 = 1 << 14;
/// The address mask in I2C_OAR2, F040 RM section 28.5.4.
const OA2MSK: u32 = 0b111 << 8;

/// The registers of the I2C, with the reset values of section 25.5.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "OAR1", offset: reg::OAR1, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "SR1", offset: reg::SR1, reset: Some(0) },
    ModelledRegister { name: "SR2", offset: reg::SR2, reset: Some(0) },
    ModelledRegister { name: "CCR", offset: reg::CCR, reset: Some(0) },
    ModelledRegister { name: "TRISE", offset: reg::TRISE, reset: Some(0) },
];

/// The registers of the PY32F040's I2C, with the reset values of F040 RM
/// section 28.5.
pub const F040_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "OAR1", offset: reg::OAR1, reset: Some(OAR1_RESET) },
    ModelledRegister { name: "OAR2", offset: reg::OAR2, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "SR1", offset: reg::SR1, reset: Some(0) },
    ModelledRegister { name: "SR2", offset: reg::SR2, reset: Some(0) },
    ModelledRegister { name: "CCR", offset: reg::CCR, reset: Some(0) },
    ModelledRegister { name: "TRISE", offset: reg::TRISE, reset: Some(0) },
];

/// The PY32F030's.
const F030: Traits = Traits {
    refused: &[
        PACKET_ERROR_CHECKING,
        (reg::CR1, !CR1, "a reserved bit of I2C_CR1"),
        (reg::OAR1, !0xFE, "a reserved bit of I2C_OAR1"),
    ],
    check_oar1: |_| None,
    addresses: false,
    filter: false,
    smbus: false,
    // "In order to NACK the 2nd byte, the ACK bit must be cleared after
    // clearing ADDR" (section 25.5.1, POS).
    acks_first: false,
    oar1: 0,
    trise: 0,
    least_freq: None,
    fast_plus: false,
    without_clock: true,
    request: |peripheral, request| Some(dma::request(peripheral, request)),
    misplaced_stop: None,
};

/// The PY32F040's I2C1.
const F040: Traits = Traits {
    refused: &[
        (reg::CR1, !(CR1 | ENPEC | PEC | SMBUS_MODE.1), "a reserved bit of I2C_CR1"),
        (reg::OAR1, !(ADDMODE | OAR1_RESET | ADD), "a reserved bit of I2C_OAR1"),
        (reg::OAR2, OA2MSK, "the I2C's address mask (OA2MSK)"),
        (reg::OAR2, !0xFF, "a reserved bit of I2C_OAR2"),
    ],
    check_oar1: f040_oar1_check,
    addresses: true,
    smbus: true,
    oar1: OAR1_RESET,
    request: |peripheral, request| Some(dma::f040_request_number(peripheral, request)),
    ..F030
};

/// The PY32F040's I2C2. F040 RM section 28.3.9: "The I2C1 module in this
/// project supports SMbus/PMbus functionality."
const F040_I2C2: Traits = Traits {
    refused: &[
        SMBUS_MODE,
        (reg::CR1, !(CR1 | ENPEC | PEC), "a reserved bit of I2C_CR1"),
        (reg::OAR1, !(ADDMODE | OAR1_RESET | ADD), "a reserved bit of I2C_OAR1"),
        (reg::OAR2, OA2MSK, "the I2C's address mask (OA2MSK)"),
        (reg::OAR2, !0xFF, "a reserved bit of I2C_OAR2"),
    ],
    smbus: false,
    ..F040
};

/// F040 RM section 28.5.3.
fn f040_oar1_check(value: u32) -> Option<&'static str> {
    if value & OAR1_RESET == 0 {
        return Some("clearing bit 14 of I2C_OAR1, which is reserved and 1 after reset");
    }
    // The table of the bits has bit 0 as reserved, where the figure has ADD0,
    // which only a 10-bit address needs. ADD[9:8] in "7-bit address mode":
    // "This register is not relevant."
    (value & (ADDMODE | 1) == 1).then_some("a reserved bit of I2C_OAR1")
}

/// Add an I2C interface, with its SCL and SDA signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&F030, description, cx);
}

/// Add one of the PY32F040's I2C interfaces.
pub fn f040_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let traits = if description.name == "I2C1" { &F040 } else { &F040_I2C2 };
    add_with(traits, description, cx);
}

#[cfg(test)]
mod tests;
