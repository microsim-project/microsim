//! The STM8S103F2 and STM8S103F3, built from their description in
//! `chips/stm8s`.

use std::sync::OnceLock;

use crate::{Description, Error};

pub use crate::chip::{Config, Mcu, Standalone};
pub use microsim_core::chip::StartUp;
pub use microsim_core::sim::Stop;

/// The part that [`device`] is: the STM8S103F3 with 8 KiB of flash in a
/// TSSOP20.
pub const PART: &str = "STM8S103F3P";

/// A part of the chip, such as `"STM8S103F3P"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&crate::stm8s::stm8s103()?, name)
}

/// The chip as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}
