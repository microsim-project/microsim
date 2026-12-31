//! RISC-V support for Microsim.
//!
//! Each core is a type of its own, in a module of its own: [`hazard3`] has the
//! Hazard3 of the RP2350. What the cores have in common is shared as functions.

pub use microsim_core::peripheral::Size;

mod alu;
mod compressed;
mod encoding;
pub mod hazard3;
