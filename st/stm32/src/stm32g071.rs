//! The STM32G071, built from its description in `chips/g0`.
//!
//! No peripheral of the G071 has a model yet: touching one stops the run,
//! naming the register.

use std::sync::OnceLock;

use microsim_core::sim::Time;

use crate::reset::Temporization;
use crate::{Datasheet, Description, Error, Family};

pub use crate::{Config, Mcu, Standalone, StartUp, Stop};

/// The part that [`device`] is: the STM32G071 with 128 KiB of flash in an
/// LQFP64, as on the NUCLEO-G071RB.
pub const PART: &str = "STM32G071RBT";

/// What the STM32G071's datasheet, DS12232 rev 5, gives that its
/// description files do not.
pub const DATASHEET: Datasheet = Datasheet {
    // Table 23: tRSTTEMPO 250 µs typical, 400 µs at most.
    temporization: Temporization { typical: Time::from_us(250), maximum: Time::from_us(400) },
};

/// A part of the STM32G071, such as `"STM32G071KBU"`.
pub fn part(name: &str) -> Result<Description, Error> {
    Description::new(Family::G0, &crate::g0::stm32g071()?, name, DATASHEET)
}

/// The STM32G071 as [`PART`].
pub fn device() -> &'static Description {
    static DEVICE: OnceLock<Description> = OnceLock::new();
    DEVICE.get_or_init(|| part(PART).unwrap_or_else(|error| panic!("{error}")))
}

#[cfg(test)]
mod tests;
