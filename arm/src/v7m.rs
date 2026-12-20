//! The ARMv7-M architecture: the core of the Cortex-M3, Cortex-M4 and
//! Cortex-M7, with the full Thumb-2 instruction set.
//!
//! A type of its own, apart from the ARMv6-M core at the crate's root. What
//! the two have in common, such as flag arithmetic, SysTick and the
//! machinery of a step, is shared as functions.

pub mod cpu;
pub mod scs;

#[cfg(test)]
mod tests;

pub use cpu::{Config, Cpu};

/// A microcontroller with an ARMv7-M core: a device in a
/// [`Sim`](microsim_core::sim::Sim), built as [`crate::mcu`] describes.
pub type Mcu = microsim_core::chip::Machine<Cpu>;

/// A simulation with a single chip with an ARMv7-M core in it.
pub type Standalone = microsim_core::chip::Standalone<Cpu>;
