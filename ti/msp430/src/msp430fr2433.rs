//! The MSP430FR2433, built from its description in `chips/fr2xx`.
//!
//! The chip is not complete yet: see [`crate::fr2xx::chip`] for what has a
//! model.

use std::sync::OnceLock;

pub use microsim_core::param::Param;
pub use microsim_core::sim::Stop;
use microsim_desc::Chip;

pub use crate::fr2xx::chip::{Config, Mcu, Standalone};

/// The chip, as its description gives it.
pub fn device() -> &'static Chip {
    static DEVICE: OnceLock<Chip> = OnceLock::new();
    DEVICE.get_or_init(|| crate::fr2xx::msp430fr2433().unwrap_or_else(|error| panic!("{error}")))
}
