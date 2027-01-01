//! The low-power UART of the PY32F032: PY32F032 Reference Manual (Chinese) V0.3
//! ("RM") chapter 29.
//!
//! The PY32L090's two are the same: PY32L090 Reference Manual (Chinese) V0.2
//! chapter 32, whose sections have the same numbers after the chapter's.
//!
//! The PY32L090's needs 5 cycles of its clock between two writes of LPUART_CR3,
//! by section 8 of Puya's application note AN1112 V1.1. Less is a finding.
//!
//! The registers and the timing are those of the STM32G0's LPUART. The model is
//! [`microsim_stm32::usart`]'s, whose documentation has what differs. RCC
//! selects its clock: see [`crate::rcc`].
//!
//! Not modelled, and a fault when selected, besides what that model lacks and
//! what the manual leaves open (see [`microsim_stm32::usart::puya`]):
//! TXOE_ALWAYS_ON, and Stop mode with UESM set and
//!
//! - PCLK or SYSCLK as its clock, as UESM asks for the LSI or the LSE (section
//!   29.4.1)
//! - a frame on either line, or DMAR set, which have to be over before it
//!   (section 29.2.13.1).

use microsim_stm32::usart::{self, TC, TXE, reg};
use microsim_stm32::{Context, Description, Direction, ModelledRegister, PeripheralDescription};

/// The cycles of its clock that the PY32L090's LPUART_CR3 needs between two
/// writes: AN1112 V1.1 section 8.
const L090_CR3_SETTLES: u64 = 5;

/// Its line of EXTI: section 12.2.7.
const LINE: u32 = 24;

/// The registers of the LPUART. Bit 23 of LPUART_ISR is reserved, and set after
/// a reset (section 29.4.6).
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "CR3", offset: reg::CR3, reset: Some(0) },
    ModelledRegister { name: "BRR", offset: reg::BRR, reset: Some(0x300) },
    ModelledRegister { name: "RQR", offset: reg::RQR, reset: Some(0) },
    ModelledRegister { name: "ISR", offset: reg::ISR, reset: Some(1 << 23 | TXE | TC) },
    ModelledRegister { name: "ICR", offset: reg::ICR, reset: Some(0) },
    ModelledRegister { name: "RDR", offset: reg::RDR, reset: Some(0) },
    ModelledRegister { name: "TDR", offset: reg::TDR, reset: Some(0) },
    ModelledRegister { name: "PRESC", offset: reg::PRESC, reset: Some(0) },
];

/// Its signals.
pub const SIGNALS: &[(&str, Direction)] = &[
    ("TX", Direction::Both),
    ("RX", Direction::Both),
    ("CTS", Direction::In),
    ("RTS", Direction::Out),
];

/// Add the LPUART, with its signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    usart::puya_lpuart_add(LINE, 0, description, cx);
}

/// Add one of the PY32L090's LPUARTs, whose lines of EXTI are in PY32L090
/// Reference Manual (Chinese) V0.2 section 10.2.4.3.
pub fn l090_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let line = if description.name == "LPUART1" { 24 } else { 25 };
    usart::puya_lpuart_add(line, L090_CR3_SETTLES, description, cx);
}

#[cfg(test)]
mod tests;
