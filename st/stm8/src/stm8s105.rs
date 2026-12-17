//! The STM8S105C4/6, STM8S105S4/6 and STM8S105K4/6, built from their
//! description in `chips/stm8s`.

use std::sync::OnceLock;

use crate::{Description, Error};

pub use crate::chip::{Config, Mcu, Standalone};
pub use microsim_core::chip::StartUp;
pub use microsim_core::sim::Stop;

/// The part that [`device`] is: the STM8S105C6 with 32 KiB of flash in an
/// LQFP48.
pub const PART: &str = "STM8S105C6T";

/// A part of the chip, such as `"STM8S105C6T"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(&crate::stm8s::stm8s105()?, name)
}

/// The chip as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}
