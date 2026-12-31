//! The registry of chips and parts by their ordering codes, whatever their
//! family.
//!
//! [`part`] looks a name such as `"ATmega328P-PU"` up in the [`registry`],
//! which lists the parts that the enabled families describe, and gives a
//! [`PartBuilder`] to wire it, program it and place it in a simulation.
//!
//! Each chip family is behind a feature of its name, and so are the parts
//! around the chips, with `parts`. Each series of the STM32 has one too, such
//! as `stm32c0`, and `stm32` turns on all of them. None is on by default.
//! `full` turns everything on.

mod builder;
pub mod registry;

pub use builder::{PartBuilder, PartError, part};
