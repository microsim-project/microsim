//! NXP's LPC microcontrollers for Microsim.
//!
//! So far this is the LPC55S69, in [`lpc55s69`].

mod anactrl;
pub mod blueprint;
mod boot;
mod bus;
mod clocks;
mod groups;
pub mod lpc55s69;
mod pll;
mod pmc;
mod syscon;

use microsim_desc::{Chip, Error};

/// The descriptions of the chips this crate models, as the registry of
/// parts by name lists them.
pub const CHIPS: &[fn() -> Result<Chip, Error>] = &[lpc55s69::description];

/// The address bit that divides Secure from Non-secure: memory and peripherals
/// are at an address with it and at the one without (UM11126 rev 2.8 section
/// 2.1.3).
const SECURE: u32 = 1 << 28;

/// What the peripherals of a chip share.
#[derive(Clone, Copy)]
struct Shared {
    gates: syscon::Gates,
    clocks: clocks::Tree,
    /// SWR_RESET resets the chip, by SWRRESETENABLE of the PMC.
    software_reset: bool,
    /// The highest frequency of the system clock that the chip is made for.
    max_hz: u64,
}
