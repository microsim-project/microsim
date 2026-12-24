//! USART: PY32F030 Reference Manual V1.6 chapter 26.
//!
//! The registers are laid out as the STM32F1's, with one status register whose
//! flags are cleared by reading it and then using the data register. The model
//! is [`microsim_stm32::usart::f4`], with the [`Traits`] of Puya's USART.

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

const TRAITS: Traits = Traits {
    over8: [0, OVER8],
    one_bit: 0,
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
    bytes: true,
    without_clock: true,
};

/// Add a USART, with its signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&TRAITS, description, cx);
}

#[cfg(test)]
mod tests;
