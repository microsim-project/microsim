//! The ATmega328P, built from its ATDF.

use std::sync::OnceLock;

use super::device::Device;

pub use super::mega::{Config, Mcu, Memory, Standalone, Stop};

/// Flash size in 16-bit words (32 KiB).
pub const FLASH_WORDS: usize = 0x4000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0100;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x08FF;

/// The ATmega328P as its ATDF describes it.
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| {
        Device::from_atdf(include_str!("../atdf/ATmega328P.atdf"))
            .expect("our models fit the ATmega328P")
    })
}
