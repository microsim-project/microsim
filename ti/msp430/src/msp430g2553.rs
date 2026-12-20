//! The MSP430G2553, built from its description in `chips/x2xx`.

use std::sync::OnceLock;

use microsim_desc::Chip;

pub use crate::bcs::{Calibrated, Crystal};
pub use crate::chip::{Config, Mcu, Standalone};
pub use crate::tlv::Adc10Calibration;
pub use microsim_core::param::Param;
pub use microsim_core::sim::Stop;

/// The chip, as its description gives it.
pub fn device() -> &'static Chip {
    static DEVICE: OnceLock<Chip> = OnceLock::new();
    DEVICE.get_or_init(|| crate::x2xx::msp430g2553().unwrap_or_else(|error| panic!("{error}")))
}
