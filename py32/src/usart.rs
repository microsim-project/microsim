//! USART: PY32F030 Reference Manual V1.6 chapter 26.
//!
//! The registers are laid out as the STM32F1's, with one status register whose
//! flags are cleared by reading it and then using the data register. The model
//! is [`microsim_stm32::usart::f4`], with the [`Traits`] of Puya's USART.
//!
//! The PY32F040's USARTs work the same: PY32F040 Reference Manual V0.2 chapter
//! 30, which says the same of these modes. Its USART1 and USART2 have LIN,
//! IrDA and smartcard mode as well.
//!
//! So do the PY32F031's: PY32F031 Reference Manual V0.6 chapter 28. Its USART1
//! has LIN mode as well.
//!
//! The PY32F032's USART1 has more: PY32F032 Reference Manual (Chinese) V0.3
//! chapter 27. What that is, the model's documentation has.
//!
//! The PY32L090's two USARTs have all of that, and more for smartcards:
//! PY32L090 Reference Manual (Chinese) V0.2 chapter 30. That a character is
//! sent again by itself after a NACK (RREPEN, TREPEN and REP_T) is a fault, as
//! the manual does not say when that is.

use microsim_stm32::usart::f4;
pub use microsim_stm32::usart::f4::*;
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

/// OVER8 in USART_CR3, section 26.5.6.
pub const OVER8: u32 = 1 << 11;

/// The registers of the USART, which has no USART_GTPR.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(TXE | TC) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: None },
    ModelledRegister { name: "BRR", offset: reg::BRR, reset: Some(0) },
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(0) },
];

/// Those of the PY32F040's USART1 and USART2.
pub const F040_REGISTERS: &[ModelledRegister] = f4::REGISTERS;

/// Those of the PY32F032's USART1, with the reset values of PY32F032 Reference
/// Manual (Chinese) V0.3 section 27.4.
pub const F032_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(1 << 31 | TXE | TC) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "BRR", offset: reg::BRR, reset: Some(0) },
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(0) },
    ModelledRegister { name: "RTOR", offset: reg::RTOR, reset: Some(0) },
];

/// Those of the PY32L090's, with the reset values of PY32L090 Reference Manual
/// (Chinese) V0.2 section 30.5. It has USART_SR at C0h and TXLSEF, its bit 31,
/// at 1. The shift register is empty after reset.
pub const L090_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(TXLSEF | TXE | TC) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "BRR", offset: reg::BRR, reset: Some(0) },
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(0) },
    ModelledRegister { name: "GTPR", offset: reg::GTPR, reset: Some(0) },
    ModelledRegister { name: "RTOR", offset: reg::RTOR, reset: Some(0) },
];

/// The PY32F030's, and the PY32F040's USART3 and USART4: "does not support lin,
/// scen, irda" (PY32F040 Reference Manual V0.2 section 30.2).
const F030: Traits = Traits {
    over8: [0, OVER8],
    one_bit: 0,
    whole_stop_bit: false,
    over8_noise: false,
    gtpr: false,
    cr1: &[(!0x3FFF, "a reserved bit of USART_CR1")],
    cr2: &[(!0x3FFF | 1 << 12 | 0xF << 4, "a reserved bit of USART_CR2")],
    cr3: &[
        (1 << 14, "a reserved ABRMOD of USART_CR3"),
        (!0x7FFF | 0b11 << 4 | 0b11 << 1, "a reserved bit of USART_CR3"),
    ],
    apb2: None,
    start_delay: 0,
    break_without_cts: false,
    write_clears_pe: false,
    address_parity: true,
    rts_checks_receiver: true,
    without_clock: true,
    bytes: true,
    modes: false,
    extended: false,
    card_extended: false,
    cr1_locked: &[],
};

/// The PY32F040's USART1 and USART2, which have all functions.
///
/// PY32F040 Reference Manual V0.2 sections 30.5.5 and 30.5.6.
const F040: Traits = Traits {
    cr2: &[(!0x7FFF | 1 << 7 | 1 << 4, "a reserved bit of USART_CR2")],
    cr3: &[(1 << 14, "a reserved ABRMOD of USART_CR3"), (!0x7FFF, "a reserved bit of USART_CR3")],
    gtpr: true,
    modes: true,
    ..F030
};

/// The PY32F031's USART1. PY32F031 Reference Manual V0.6 chapter 28: "USART1
/// supports LIN, USART2 and USART3 have exactly the same functions, and do not
/// support IrDA, LIN and SmartCard", and all three "only support 1-bit and
/// 2-bit" stop bits.
const F031_USART1: Traits = Traits {
    cr2: &[(!0x7FFF | 1 << 12 | 1 << 7 | 1 << 4, "a reserved bit of USART_CR2")],
    modes: true,
    ..F030
};
/// The PY32F031's USART2 and USART3.
const F031: Traits = Traits {
    cr2: &[
        (LINEN | LBDIE | LBDL, "LIN mode (LINEN, LBDIE, LBDL), which only USART1 has"),
        F030.cr2[0],
    ],
    ..F030
};

/// The PY32F032's USART1, which has LIN mode. PY32F032 Reference Manual
/// (Chinese) V0.3 sections 27.4.4 to 27.4.6.
const F032: Traits = Traits {
    cr1: &[(!(0x3FFF | MSBFIRST | SWAP | DATAINV), "a reserved bit of USART_CR1")],
    cr2: &[(!(0x7FFF | RTOEN) | 1 << 12 | 1 << 7 | 1 << 4, "a reserved bit of USART_CR2")],
    cr3: &[(!(0x7FFF | RTOIE) | 0b11 << 4 | 0b11 << 1, "a reserved bit of USART_CR3")],
    modes: true,
    extended: true,
    cr1_locked: &[(
        M | WAKE | PCE | PS | MSBFIRST | SWAP | DATAINV,
        "changing USART_CR1's M, WAKE, PCE, PS, MSBFIRST, SWAP or DATAINV while UE is set",
    )],
    ..F030
};

/// The PY32L090's, which have all functions. PY32L090 Reference Manual
/// (Chinese) V0.2 sections 30.5.4 to 30.5.6.
const L090: Traits = Traits {
    cr1: F032.cr1,
    cr2: &[
        (0b111 << 28, "a smartcard's characters sent again (USART_CR2 RREPEN, TREPEN and REP_T)"),
        (!(0x7FFF | RTOEN | ERSW) | 1 << 7 | 1 << 4, "a reserved bit of USART_CR2"),
    ],
    cr3: &[(!(0x7FFF | RTOIE | EOBIE | TXLSEIE), "a reserved bit of USART_CR3")],
    gtpr: true,
    modes: true,
    extended: true,
    card_extended: true,
    cr1_locked: &[(
        MSBFIRST | SWAP | DATAINV,
        "changing USART_CR1's MSBFIRST, SWAP or DATAINV while UE is set",
    )],
    ..F030
};

/// Add a USART, with its signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&F030, description, cx);
}

/// Add one of the PY32F031's USARTs.
pub fn f031_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let traits = if description.name == "USART1" { &F031_USART1 } else { &F031 };
    add_with(traits, description, cx);
}

/// Add the PY32F032's USART1.
pub fn f032_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&F032, description, cx);
}

/// Add the PY32F040's USART1 or USART2.
pub fn f040_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&F040, description, cx);
}

/// Add one of the PY32L090's USARTs.
pub fn l090_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&L090, description, cx);
}

#[cfg(test)]
mod tests;
