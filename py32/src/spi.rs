//! SPI, the serial peripheral interface: PY32F030 Reference Manual V1.6 chapter
//! 27.
//!
//! The model is [`microsim_stm32::spi::f4`], with the [`Traits`] of each chip's
//! interface.

use microsim_stm32::clocks::Apb;
pub use microsim_stm32::spi::f4::*;
use microsim_stm32::{Context, Description, ModelledRegister, PeripheralDescription};

use crate::dma;

/// The registers of an SPI interface, with the reset values of section 27.4.
pub const REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(TXE) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
];

/// Those of the PY32F040: its reference manual V0.2 section 29.5.
pub const F040_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(TXE) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "CRCPR", offset: reg::CRCPR, reset: Some(7) },
    ModelledRegister { name: "RXCRCR", offset: reg::RXCRCR, reset: Some(0) },
    ModelledRegister { name: "TXCRCR", offset: reg::TXCRCR, reset: Some(0) },
    ModelledRegister { name: "I2SCFGR", offset: reg::I2SCFGR, reset: Some(0) },
    ModelledRegister { name: "I2SPR", offset: reg::I2SPR, reset: Some(2) },
];

/// Those of the PY32F031: its reference manual V0.6 section 29.5.
pub const F031_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(F031_CR2_RESET) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(TXE) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "CRCPR", offset: reg::CRCPR, reset: Some(7) },
    ModelledRegister { name: "RXCRC", offset: reg::RXCRCR, reset: Some(0) },
    ModelledRegister { name: "TXCRC", offset: reg::TXCRCR, reset: Some(0) },
    ModelledRegister { name: "I2SCFGR", offset: reg::I2SCFGR, reset: Some(0) },
    ModelledRegister { name: "I2SPR", offset: reg::I2SPR, reset: Some(0) },
];
/// Bits 10:8 are reserved, and set after reset.
const F031_CR2_RESET: u32 = 0b111 << 8;

/// Those of the PY32L090: its reference manual (Chinese) V0.2 section 33.5,
/// with the PY32F031's reset values.
pub const L090_REGISTERS: &[ModelledRegister] = F031_REGISTERS;

/// Those of the PY32F032: its reference manual (Chinese) V0.3 section 30.5.
/// SPI2 has no I2S mode, so SPI_I2SPR of that one reads as 0.
pub const F032_REGISTERS: &[ModelledRegister] = &[
    ModelledRegister { name: "CR1", offset: reg::CR1, reset: Some(0) },
    ModelledRegister { name: "CR2", offset: reg::CR2, reset: Some(0) },
    ModelledRegister { name: "SR", offset: reg::SR, reset: Some(TXE) },
    ModelledRegister { name: "DR", offset: reg::DR, reset: Some(0) },
    ModelledRegister { name: "CRCPR", offset: reg::CRCPR, reset: Some(7) },
    ModelledRegister { name: "RXCRC", offset: reg::RXCRCR, reset: Some(0) },
    ModelledRegister { name: "TXCRC", offset: reg::TXCRCR, reset: Some(0) },
    ModelledRegister { name: "I2SCFGR", offset: reg::I2SCFGR, reset: Some(0) },
    ModelledRegister { name: "I2SPR", offset: reg::I2SPR, reset: Some(2) },
];

/// Add an SPI interface, with its SCK, MOSI, MISO and NSS signals.
pub fn add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&F030, Apb::One, description, cx);
}

/// Add the PY32F002B's SPI interface, but for the bits that [`crate::f002b`]
/// takes away.
pub(crate) fn f002b_add(description: &PeripheralDescription, cx: &mut Context) {
    add_with(&F002B, Apb::One, description, cx);
}

/// Add the PY32F002B-C's SPI interface, but for the bits that
/// [`crate::f002b_c`] takes away.
pub(crate) fn f002b_c_add(description: &PeripheralDescription, cx: &mut Context) {
    add_with(&F002B_C, Apb::One, description, cx);
}

/// Add one of the PY32F031's SPI interfaces.
pub fn f031_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let traits = if description.name == "SPI1" { &F031_SPI1 } else { &F031_SPI2 };
    add_with(traits, Apb::One, description, cx);
}

/// Add one of the PY32F032's SPI interfaces.
pub fn f032_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    let traits = if description.name == "SPI1" { &F032_SPI1 } else { &F032_SPI2 };
    add_with(traits, Apb::One, description, cx);
}

/// Add one of the PY32L090's SPI interfaces.
pub fn l090_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&L090, Apb::One, description, cx);
}

/// Add the PY32F040's SPI interface.
pub fn f040_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&F040, Apb::One, description, cx);
}

/// Add the PY32F040-E's SPI interface.
pub fn f040_e_add(description: &PeripheralDescription, _: &Description, cx: &mut Context) {
    add_with(&F040_E, Apb::One, description, cx);
}

/// Table 5-35 of the datasheets of the PY32F030 (V1.8), the PY32F003 (V1.9) and
/// the PY32F002A (V0.2) has the limits.
const F030: Traits = Traits {
    has_dff: false,
    frames: None,
    has_clrtxfifo: false,
    full: 3,
    packs: true,
    cr2_reserved: 0b11 << 3,
    cr2: 0,
    i2spr: 2,
    fastest: |_| 12_000_000,
    target_fastest: None,
    target_limit: (4, false),
    nss_setup: 4,
    miso_release: 2,
    busy_delay: 0,
    receives_at_capture: false,
    target_finishes: false,
    without_clock: true,
    has_crc: false,
    has_f4_crc: false,
    has_i2s: false,
    models_i2s: true,
    // PY32F040 Datasheet V1.1 section 5.3.22.3.
    i2s_target_fastest: 7_000_000,
    null_registers: false,
    request: Some(dma::request),
    has_es0287: false,
    nss_ends_frame: false,
    modf_blocks_its_clear: Some(false),
    target_lsb_first: true,
    takes_bytes_of_words: false,
    has_an1034: false,
    has_an1065: true,
};
/// AN1065 is about the PY32F030, PY32F003 and PY32F002A.
const F002B: Traits = Traits { has_dff: true, has_an1065: false, ..F030 };
const F002B_C: Traits =
    Traits { frames: Some(2), has_clrtxfifo: true, full: 1, target_limit: (8, true), ..F002B };
/// PY32F040 Datasheet V1.1 table 5-39 has the limits: 24 MHz for a controller,
/// and for a target 18 MHz, a quarter of the fastest PCLK.
const F040: Traits = Traits {
    frames: Some(4),
    has_clrtxfifo: true,
    full: 3,
    packs: false,
    cr2_reserved: 0xFF << 8 | 1 << 3,
    fastest: |_| 24_000_000,
    target_limit: (4, true),
    nss_setup: 2,
    has_crc: true,
    has_i2s: true,
    request: Some(dma::f040_request_number),
    has_an1034: true,
    ..F002B
};
/// The PY32F040-E's: PY32F040-E Reference Manual V0.2 chapter 30 and Datasheet
/// V1.2 table 5-39. AN1034E is not about it.
// TODO: check on hardware whether the warnings of AN1034E V1.7 section 12 hold
// for the PY32F040-E too. Puya's HAL has the same driver for both.
const F040_E: Traits = Traits { has_an1034: false, ..F040 };

/// The PY32F031's SPI1. PY32F031 Datasheet V1.1 table 5-41 has the limits of
/// SCK, 36 MHz to send or to receive only and 24 MHz to do both. Table 5-42 has
/// a CK of 64 times fS, which is 192 kHz at most.
///
/// Puya's SVD resets SPI_CR2 to 0, so its reserved bits 10:8 may be written
/// either way.
// TODO: check on hardware what SPI_CR2 is after reset, and what AN1038 V1.6
// says of SCK at PCLK / 2: that the DMA only keeps up with frames of 16 bits.
const F031_SPI1: Traits = Traits {
    cr2_reserved: 0xF8 << 8 | 1 << 3,
    cr2: F031_CR2_RESET,
    i2spr: 0,
    fastest: |on| if on.sends && on.receives { 24_000_000 } else { 36_000_000 },
    i2s_target_fastest: 12_288_000,
    request: Some(dma::f031_request_number),
    ..F040_E
};
/// The PY32F031's SPI2. PY32F031 Reference Manual V0.6 chapter 29: "the SPI2
/// module does not include I2S and SPI CRC functions." Puya's HAL clears I2SMOD
/// on it all the same.
const F031_SPI2: Traits =
    Traits { has_crc: false, has_i2s: false, null_registers: true, ..F031_SPI1 };

/// The PY32F032's SPI1. PY32F032 Datasheet V0.11 table 5-41 has the limits: 36
/// MHz for a controller, and 24 MHz for a target with PCLK at 48 MHz or more,
/// so half of PCLK. It releases MISO after "2.5*Tpclk", which the model rounds
/// up. A target's CK of 64 times fS is as fast as the PY32F031's.
const F032_SPI1: Traits = Traits {
    // FRF, bit 15, is refused by name.
    cr2_reserved: 0x7F << 8 | 1 << 3,
    fastest: |_| 36_000_000,
    target_fastest: Some(|_| 24_000_000),
    target_limit: (2, true),
    miso_release: 3,
    i2s_target_fastest: 12_288_000,
    request: Some(dma::f032_request_number),
    ..F040_E
};
/// The PY32F032's SPI2. PY32F032 Reference Manual (Chinese) V0.3 chapter 30 has
/// both I2S mode and the CRC on SPI1, and says of SPI2 only that it does not
/// support I2S mode, where the PY32F031's manual denies it the CRC too. So the
/// model has the CRC on it.
// TODO: check on hardware.
const F032_SPI2: Traits = Traits { has_i2s: false, null_registers: true, ..F032_SPI1 };

/// The PY32L090's, both of which have I2S mode and the CRC: PY32L090 Reference
/// Manual (Chinese) V0.2 chapter 33. PY32L090 Datasheet V1.4 table 5-54 has the
/// limits: 36 MHz for a controller and for a target, whose SCK may be half of
/// PCLK (section 33.2.1). Table 5-55 has a CK of 64 times fS, which is 192 kHz
/// at most.
const L090: Traits = Traits {
    cr2_reserved: 0x78 << 8 | 1 << 3,
    cr2: F031_CR2_RESET,
    i2spr: 0,
    target_fastest: None,
    miso_release: 2,
    request: Some(dma::l090_request_number),
    ..F032_SPI1
};

#[cfg(test)]
mod tests;
