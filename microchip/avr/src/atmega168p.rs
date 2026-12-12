//! The ATmega168P, built from its ATDF. It has the ATmega328P's
//! peripherals, with half the flash and SRAM.

use std::sync::OnceLock;

use super::device::Device;
use super::mega::Config;

/// The ATmega168P as its ATDF describes it.
pub fn device() -> &'static Device {
    static DEVICE: OnceLock<Device> = OnceLock::new();
    DEVICE.get_or_init(|| {
        Device::from_atdf(include_str!("../atdf/ATmega168P.atdf"))
            .expect("our models fit the ATmega168P")
    })
}

/// An ATmega168P with a clock source of `source_hz`.
pub fn config(source_hz: u64) -> Config {
    Config { device: device(), source_hz }
}
