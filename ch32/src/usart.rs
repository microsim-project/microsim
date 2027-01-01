//! The USART: reference manual V1.9 chapter 12.
//!
//! The registers are laid out as the STM32F1's, with one status register whose
//! flags are cleared by reading it and then using the data register. The model
//! is [`microsim_stm32::usart::f4`], with the [`Traits`] of WCH's USART. Its
//! faults have ST's names of the registers, such as USART_CR1 for USART_CTLR1.
//!
//! The clock is HCLK (section 12.3), as the chip has no APB prescaler. After TE
//! is set "an idle frame is sent, which is 10 or 11 bits high" (section 12.2).
//! The manual does not have the times of the flags, nor the samples of a bit.
//! They are those of the model.
// TODO: measure on hardware: the samples of a bit and of a start bit, when RXNE,
// TC and IDLE rise and SBK clears, and whether TC and PE clear as the manual
// says.
//!
//! LIN, IrDA and smartcard mode (sections 12.6, 12.7 and 12.10.5) are the
//! model's, which follows Puya's manual for what WCH's leaves out:
//!
//! - SBK sends a LIN break of 13 bits. ST's RM0383 rev 4 section 19.3.8 has the
//!   same.
//! - An IrDA pulse lasts 3/16 of a bit, or three periods of HCLK / PSC with
//!   IRLP. A received one counts from two periods of HCLK / PSC on. So has it
//!   section 19.3.12 of RM0383.
//! - A receiver's NACK is in the last bit of the 1.5 stop bits.
// TODO: measure these on hardware.
//!
//! Not modelled, and a fault, besides what the model refuses: a break with CTSE
//! set, reserved bits, and any access without the clock in RCC. So is one to a
//! byte, as the manual does not say what it does, but for a byte of USART_DATAR
//! in frames without a ninth bit, which ch32fun's examples have the DMA read
//! and write.

use microsim_stm32::usart::f4::{self, reg};
pub use microsim_stm32::usart::f4::{SIGNALS, Traits};
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

/// The registers of the USART, section 12.10.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "STATR", offset: reg::SR, reset: Some(f4::TXE | f4::TC) },
    ModelledRegister { name: "DATAR", offset: reg::DR, reset: None },
    ModelledRegister { name: "BRR", offset: reg::BRR, reset: Some(0) },
    ModelledRegister { name: "CTLR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CTLR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "CTLR3", offset: reg::CR3, reset: Some(0) },
    ModelledRegister { name: "GPR", offset: reg::GTPR, reset: Some(0) },
];

const TRAITS: Traits = Traits {
    over8: [0, 0],
    one_bit: 0,
    whole_stop_bit: false,
    over8_noise: false,
    gtpr: true,
    cr1: &[(!0x3FFF, "a reserved bit of USART_CTLR1")],
    cr2: &[(!0x7FFF | 1 << 7 | 1 << 4, "a reserved bit of USART_CTLR2")],
    cr3: &[(!0x07FF, "a reserved bit of USART_CTLR3")],
    apb2: None,
    start_delay: 0,
    break_without_cts: false,
    // Section 12.10.1 has PE cleared by "a read of this bit and then a read of
    // the data register".
    write_clears_pe: false,
    address_parity: true,
    rts_checks_receiver: true,
    without_clock: false,
    bytes: false,
    modes: true,
    extended: false,
    card_extended: false,
    cr1_locked: &[],
};

/// Add a USART, with its signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    f4::add_with(&TRAITS, description, cx);
}

#[cfg(test)]
mod tests;
