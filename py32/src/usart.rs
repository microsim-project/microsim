//! USART: PY32F030 Reference Manual V1.6 chapter 26.
//!
//! The registers are laid out as the STM32F1's, with one status register whose
//! flags are cleared by reading it and then using the data register. The model
//! is [`microsim_stm32::usart::f4`].

pub use microsim_stm32::usart::f4::*;

#[cfg(test)]
mod tests;
