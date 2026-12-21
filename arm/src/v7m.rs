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
