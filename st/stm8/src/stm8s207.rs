//! The STM8S207xx, built from its description in `chips/stm8s`.

use std::sync::OnceLock;

use crate::{Description, Error};

pub use crate::chip::{Config, Mcu, Standalone};
pub use microsim_core::chip::StartUp;
pub use microsim_core::sim::Stop;

/// The part that [`device`] is: the STM8S207RB with 128 KiB of flash in an
/// LQFP64.
pub const PART: &str = "STM8S207RBT";

/// A part of the chip, such as `"STM8S207RBT"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&crate::stm8s::stm8s207()?, name)
}

/// The chip as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}
