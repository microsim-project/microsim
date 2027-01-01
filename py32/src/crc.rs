//! The CRC calculation unit: PY32F030 Reference Manual V1.6 chapter 13.
//!
//! Each word written to CRC_DR goes into a CRC of the polynomial 0x04C1_1DB7,
//! most significant bit first, and a read of CRC_DR gives the CRC so far.
//! RESET in CRC_CR sets it to 0xFFFF_FFFF. CRC_IDR keeps a byte.
//!
//! A computation takes 4 HCLK cycles (section 13.2), and a write to CRC_DR
//! before it ends waits for it (section 13.3.1): the core stalls. So does a
//! read, in the model. An access from outside the core cannot wait, so for the
//! DMA or a debugger that is a fault.
// TODO: measure on hardware: whether a read of CRC_DR waits for a computation.
// The manual has only writes "blocked", and a read return "the result of the
// last CRC calculation". Puya's HAL reads right after the last write.
//!
//! It is the unit of the STM32F4, whose model this is: see
//! [`microsim_stm32::crc::fixed`].
//!
//! Not modelled, and a fault: accesses narrower than a word, as the unit
//! takes "32-bit data input" (section 13.2), and reserved bits.
//!
//! The PY32F040's is the same. The PY32F040 Reference Manual V0.2 "supports
//! configuration of CRC initial values" (section 13.2), and names a register
//! CRC_INIT in the description of RESET (section 13.4.3), but it has no such
//! register in its list, so an access past CRC_CR is a fault there too.
//!
//! The PY32L090's has a programmable polynomial and initial value, and takes
//! half-words and bytes too (PY32L090 Reference Manual (Chinese) V0.2 chapter
//! 11). It is the unit of the STM32C0: see [`microsim_stm32::crc`].

pub use fixed::REGISTERS;
pub use microsim_stm32::crc::REGISTERS as L090_REGISTERS;
use microsim_stm32::crc::{self, fixed};
use microsim_stm32::{Context, PeripheralDescription};

use crate::Description;

/// Add the CRC.
pub fn add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    fixed::add(description, chip, cx);
}

/// Add the PY32L090's CRC.
pub fn l090_add(description: &PeripheralDescription, chip: &Description, cx: &mut Context) {
    crc::add(description, chip, cx);
}

#[cfg(test)]
mod tests;
