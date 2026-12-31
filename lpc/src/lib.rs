//! NXP's LPC microcontrollers for Microsim.
//!
//! So far this is the LPC55S69, in [`lpc55s69`].

pub mod blueprint;
mod boot;
pub mod lpc55s69;
mod unmodelled;

use microsim_desc::{Chip, Error};

/// The descriptions of the chips this crate models, as the registry of
/// parts by name lists them.
pub const CHIPS: &[fn() -> Result<Chip, Error>] = &[lpc55s69::description];

/// The address bit that divides Secure from Non-secure: memory and peripherals
/// are at an address with it and at the one without (UM11126 rev 2.8 section
/// 2.1.3).
const SECURE: u32 = 1 << 28;
