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
//! Not modelled, and a fault, besides what the model refuses: LIN, IrDA and
//! smartcard mode, 0.5 and 1.5 stop bits, a break with CTSE set, reserved bits,
//! and any access without the clock in RCC. So is one to a byte, as the manual
//! does not say what it does, but for a byte of USART_DATAR in frames without a
//! ninth bit, which ch32fun's examples have the DMA read and write. USART_GPR,
//! which only those modes use, keeps what is written.
// TODO: model those modes. The manual lacks the length of a LIN break that is
// sent, and that of an IrDA pulse.

use microsim_stm32::usart::f4::{self, IREN, IRLP, LBDIE, LBDL, LINEN, NACK, SCEN, STOP_HALF, reg};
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
    cr2: &[
        (LINEN | LBDL | LBDIE, "USART LIN mode (USART_CTLR2 LINEN, LBDL and LBDIE)"),
        (STOP_HALF, "0.5 or 1.5 stop bits (USART_CTLR2 STOP)"),
        (!0x7FFF | 1 << 7 | 1 << 4, "a reserved bit of USART_CTLR2"),
    ],
    cr3: &[
        (SCEN | NACK, "USART smartcard mode (USART_CTLR3 SCEN and NACK)"),
        (IREN | IRLP, "USART IrDA mode (USART_CTLR3 IREN and IRLP)"),
        (!0x07FF, "a reserved bit of USART_CTLR3"),
    ],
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
    modes: false,
    extended: false,
};

/// Add a USART, with its signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    f4::add_with(&TRAITS, description, cx);
}

#[cfg(test)]
mod tests;
