//! Nordic's microcontrollers for Microsim.
//!
//! So far this is the nRF52840, in [`nrf52840`].

pub mod blueprint;
mod egu;
mod fpu;
mod interface;
pub mod nrf52840;
mod ppi;
mod unmodelled;

use microsim_desc::{Chip, Error};

/// The descriptions of the chips this crate models, as the registry of
/// parts by name lists them.
pub const CHIPS: &[fn() -> Result<Chip, Error>] = &[nrf52840::description];
