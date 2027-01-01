//! I2C, the I²C interface: PY32F030 Reference Manual V1.6 chapter 25.
//!
//! The registers are laid out as the STM32F1's, with two status registers. The
//! model is [`microsim_stm32::i2c::f4`], with the [`Traits`] of Puya's I2C.
//!
//! The PY32F040's has 10-bit addresses and a second one of its own as well:
//! PY32F040 Reference Manual V0.2 chapter 28, cited as "F040 RM".
//!
//! The PY32F031's has fast mode plus and a hold time for SDA: PY32F031
//! Reference Manual V0.6 chapter 27, cited as "F031 RM". That chapter also has
//! SMBus mode, packet error checking and 10-bit addresses, of which some of its
//! registers say that they are not there, and Puya's header has none of them.
//! They are faults.
//!
//! The PY32F032's has three addresses, 10-bit ones, and an enable for each
//! event: PY32F032 Reference Manual (Chinese) V0.3 chapter 26, cited as "F032
//! RM".
//!
//! The PY32L090's two have fast mode plus, a hold time for SDA, two addresses,
//! of which the second has a mask, and 10-bit ones, packet error checking with
//! the DMA too, and SMBus mode with programmable time limits: PY32L090
//! Reference Manual (Chinese) V0.2 chapter 29, cited as "L090 RM". Losing the
//! bus to another controller is a finding there, as Puya's application note
//! AN1112 V1.1 section 5 does not support arbitration.
//!
//! Not modelled, and a fault: WUPEN, with which its address wakes the chip from
//! Stop mode (section 26.3.10, and L090 RM section 29.6). The manual does not
//! say what clocks the I2C until the HSI runs, nor what it does with SCL. The
//! time limit of the wake-up has no effect without it.
// TODO: check on hardware: those, and I2C_TRISE after reset, for which the
// manual has 0x82 and Puya's SVD 2.

pub use microsim_stm32::i2c::f4::*;
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

use crate::dma;

/// Bit 14 of the PY32F040's I2C_OAR1, which is reserved and 1 after reset.
const OAR1_RESET: u32 = 1 << 14;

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

/// The registers of the PY32F031's I2C, with the reset values of F031 RM
/// section 27.5. I2C_OAR2 is "fixed to 0", and Puya's header does not have it.
pub const F031_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "OAR1", offset: reg::OAR1, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "SR1", offset: reg::SR1, reset: Some(0) },
    ModelledRegister { name: "SR2", offset: reg::SR2, reset: Some(0) },
    ModelledRegister { name: "CCR", offset: reg::CCR, reset: Some(0) },
    ModelledRegister { name: "TRISE", offset: reg::TRISE, reset: Some(F031_TRISE_RESET) },
];
/// The registers of the PY32F032's I2C, with the reset values of F032 RM
/// section 26.4. The figure of I2C_CR1 has WKUP_CNT at 0, and its table at 10.
pub const F032_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "OAR1", offset: reg::OAR1, reset: Some(0) },
    ModelledRegister { name: "OAR2", offset: reg::OAR2, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "SR1", offset: reg::SR1, reset: Some(0) },
    ModelledRegister { name: "SR2", offset: reg::SR2, reset: Some(0) },
    ModelledRegister { name: "CCR", offset: reg::CCR, reset: Some(0) },
    ModelledRegister { name: "TRISE", offset: reg::TRISE, reset: Some(F031_TRISE_RESET) },
    ModelledRegister { name: "OAR3", offset: reg::OAR3, reset: Some(0) },
];
/// The registers of the PY32L090's I2Cs, with the reset values of L090 RM
/// section 29.8. The figure of I2C_CR1 has WKUP_CNT at 0, and its table at 10.
pub const L090_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "OAR1", offset: reg::OAR1, reset: Some(0) },
    ModelledRegister { name: "OAR2", offset: reg::OAR2, reset: Some(0) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "SR1", offset: reg::SR1, reset: Some(0) },
    ModelledRegister { name: "SR2", offset: reg::SR2, reset: Some(0) },
    ModelledRegister { name: "CCR", offset: reg::CCR, reset: Some(0) },
    ModelledRegister { name: "TRISE", offset: reg::TRISE, reset: Some(F031_TRISE_RESET) },
    ModelledRegister { name: "TIMEOUTR", offset: reg::TIMEOUTR, reset: Some(0) },
];
/// THLDDATA is 1 and TRISE 2.
const F031_TRISE_RESET: u32 = 0x82;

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
    has_trise: true,
    smbus: false,
    smbus_extended: false,
    // "In order to NACK the 2nd byte, the ACK bit must be cleared after
    // clearing ADDR" (section 25.5.1, POS).
    acks_first: false,
    oar1: 0,
    trise: 0,
    least_freq: None,
    takes_wrong_freq: false,
    least_times: None,
    // Section 25.5.5: TxE "is not set during the sending address phase".
    txe_with_addr: false,
    addr_is_read_only: true,
    // F040 RM section 28.5.6: "return ACK after receiving PEC (if ACK = 1)".
    nacks_code: false,
    extended: false,
    fast_plus: false,
    without_clock: true,
    request: |peripheral, request| Some(dma::request(peripheral, request)),
    misplaced_stop: None,
    lost_bus: None,
};

/// The PY32F031's.
const F031: Traits = Traits {
    refused: &[
        PACKET_ERROR_CHECKING,
        (reg::CR1, SMBUS | SMBTYPE | ENARP, "the I2C's SMBus mode (SMBUS, SMBTYPE, ENARP)"),
        (reg::CR1, !CR1, "a reserved bit of I2C_CR1"),
        (reg::OAR1, ADDMODE | ADD & !0xFE, "the I2C's 10-bit addresses (ADDMODE, ADD[9:8], ADD0)"),
        (reg::OAR1, !(ADDMODE | ADD), "a reserved bit of I2C_OAR1"),
    ],
    trise: F031_TRISE_RESET,
    fast_plus: true,
    request: |peripheral, request| Some(dma::f031_request_number(peripheral, request)),
    ..F030
};

/// The time limit of a wake-up in the PY32F032's I2C_CR1, F032 RM section
/// 26.4.1.
const WKUP: u32 = 0b1111 << 16;
/// It lets the PY32F032's I2C wake the chip.
const WUPEN: u32 = 1 << 2;

/// The PY32F032's.
const F032: Traits = Traits {
    refused: &[
        (reg::CR1, WUPEN, "the I2C's wake-up from Stop mode (WUPEN)"),
        (reg::CR1, !(CR1 | WKUP), "a reserved bit of I2C_CR1"),
        (reg::CR2, ITEVTEN | ITBUFEN, "a reserved bit of I2C_CR2"),
        (reg::OAR1, !(ADDMODE | ADD), "a reserved bit of I2C_OAR1"),
        (reg::OAR2, !(OA2MSK | 0xFF), "a reserved bit of I2C_OAR2"),
        (reg::OAR3, !0xFF, "a reserved bit of I2C_OAR3"),
    ],
    addresses: true,
    // F032 RM sections 26.3.4 and 26.4.2: 4 MHz in standard mode, and 8 MHz in
    // fast mode.
    least_freq: Some((4, 8)),
    extended: true,
    request: |peripheral, request| Some(dma::f032_request_number(peripheral, request)),
    ..F031
};

/// The PY32L090's.
const L090: Traits = Traits {
    refused: &[
        (reg::CR1, WUPEN, "the I2C's wake-up from Stop mode (WUPEN)"),
        (reg::CR1, !(CR1 | ENPEC | PEC | SMBUS_MODE.1 | WKUP), "a reserved bit of I2C_CR1"),
        (reg::OAR1, !(ADDMODE | ADD), "a reserved bit of I2C_OAR1"),
        (reg::OAR2, !(OA2MSK | 0xFF), "a reserved bit of I2C_OAR2"),
        (
            reg::TIMEOUTR,
            !(TEXTEN | TIMEOUTB | TIMOUTEN | TIDLE | TIMEOUTA),
            "a reserved bit of I2C_TIMEOUTR",
        ),
    ],
    // AN1112 V1.1 section 5: arbitration between controllers is not supported.
    lost_bus: Some("an I2C that lost the bus to another controller (AN1112 section 5)"),
    smbus: true,
    smbus_extended: true,
    // L090 RM section 29.3.9: a controller that receives answers the code with
    // a NACK "whatever the result of the check is".
    nacks_code: true,
    extended: false,
    request: |peripheral, request| Some(dma::l090_request_number(peripheral, request)),
    ..F032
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

/// Add one of the PY32F031's I2C interfaces.
pub fn f031_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&F031, description, cx);
}

/// Add the PY32F032's I2C interface.
pub fn f032_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&F032, description, cx);
}

/// Add one of the PY32L090's I2C interfaces.
pub fn l090_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&L090, description, cx);
}

/// Add one of the PY32F040's I2C interfaces.
pub fn f040_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let traits = if description.name == "I2C1" { &F040 } else { &F040_I2C2 };
    add_with(traits, description, cx);
}

#[cfg(test)]
mod tests;
