//! The ARMv8-M architecture with the Main Extension: the core of the
//! Cortex-M33.
//!
//! A type of its own, apart from the ARMv7-M core in [`v7m`](crate::v7m).
//! The instructions that both run alike are shared as functions.

mod coprocessor;
pub mod cpu;
mod monitor;
mod mpu;
mod priority;
pub mod scs;
mod security;

#[cfg(test)]
mod tests;

pub use coprocessor::{Context, Coprocessor, Instruction, Operation, Outcome, Port};
pub use cpu::{Config, Cpu};
pub use monitor::GlobalMonitor;
pub use security::{Attribute, Idau, Purpose, Security};

/// A microcontroller with an ARMv8-M core: a device in a
/// [`Sim`](microsim_core::sim::Sim), built as [`crate::mcu`] describes.
pub type Mcu = microsim_core::chip::Machine<Cpu>;

/// A simulation with a single chip with an ARMv8-M core in it.
pub type Standalone = microsim_core::chip::Standalone<Cpu>;
