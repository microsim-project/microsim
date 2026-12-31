//! SPI1: reference manual V1.9 chapter 14.
//!
//! The registers are laid out as the STM32F1's, with a Tx and an Rx buffer of
//! one frame. The model is [`microsim_stm32::spi::f4`], with the [`Traits`] of
//! WCH's SPI. Its faults have ST's names of the registers, such as SPI_CR1 for
//! SPI_CTLR1.
//!
//! SCK is HCLK divided by 2 to 256 (section 14.3.1), as the chip has no APB
//! prescaler, and at most 24 MHz (datasheet V1.8 table 3-22). A frame has 8
//! bits, or 16 with DFF. CPOL and CPHA are as section 14.3.1 and figures 14-2
//! to 14-5 have them. Table 14-1 gives modes 1 and 2 other values.
//!
//! Not modelled, and a fault, besides what the model refuses: SPI_HSCR, of
//! which the manual does not say when "high-speed read mode" samples MISO, the
//! LSB first in a target, which "is only supported by SPI as host", the CRC
//! with BIDIMODE or RXONLY, as it "can only be used in full-duplex mode", an
//! access to a byte of SPI_DATAR in frames of 16 bits, and setting SPE or MSTR
//! in the write that clears MODF.
//!
//! SPI_CTLR1 at 0 can be read, and written with 0, with the clock off in RCC.
//! ch32fun's example spi_slave does so.
// TODO: measure on hardware: what SPI_HSCR does, when BSY rises after a write
// of SPI_DATAR, what an NSS that rises within a frame does, what clearing SPE
// does to a target's frame, whether the write that clears MODF can set SPE and
// MSTR, what a byte of SPI_DATAR has in frames of 16 bits, and whether a write
// with the clock off is lost.

use microsim_stm32::clocks::Apb;
pub use microsim_stm32::spi::f4::SIGNALS;
use microsim_stm32::spi::f4::{TXE, Traits, add_with, reg};
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

/// The registers of table 14-2, but for SPI_HSCR.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CTLR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CTLR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "STATR", offset: reg::SR, reset: Some(TXE) },
    ModelledRegister { name: "DATAR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "CRCR", offset: reg::CRCPR, reset: Some(7) },
    ModelledRegister { name: "RCRCR", offset: reg::RXCRCR, reset: Some(0) },
    ModelledRegister { name: "TCRCR", offset: reg::TXCRCR, reset: Some(0) },
];

const TRAITS: Traits = Traits {
    has_dff: true,
    frames: Some(1),
    has_clrtxfifo: false,
    full: 0,
    packs: false,
    cr2_reserved: 0xFF << 8 | 0b11 << 3,
    cr2: 0,
    i2spr: 0,
    // Datasheet V1.8 table 3-22 has these times too, and tdis(SO) of 0 to 10
    // ns, which is less than a cycle.
    fastest: |_| 24_000_000,
    target_fastest: Some(|_| 24_000_000),
    // Section 14.1: "up to half of FHCLK".
    target_limit: (2, true),
    nss_setup: 2,
    miso_release: 0,
    busy_delay: 0,
    // Section 14.2.2: RXNE is set "when the last sample clock edge of the data
    // word comes".
    receives_at_capture: true,
    target_finishes: false,
    without_clock: true,
    has_crc: true,
    has_f4_crc: false,
    has_i2s: false,
    models_i2s: false,
    i2s_target_fastest: 0,
    null_registers: false,
    request: None,
    has_es0287: false,
    nss_ends_frame: false,
    modf_blocks_its_clear: None,
    target_lsb_first: false,
    takes_bytes_of_words: false,
    has_an1034: false,
    has_an1065: false,
};

/// Add an SPI, with its signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    // PCLK is HCLK.
    add_with(&TRAITS, Apb::Two, description, cx);
}

#[cfg(test)]
mod tests;
