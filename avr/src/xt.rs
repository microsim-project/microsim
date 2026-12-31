//! The AVRxt core, of the tinyAVR 0-, 1- and 2-series, the megaAVR 0-series
//! and the AVR Dx, and what is around it.
//!
//! It runs the instructions of the classic core with other timing, has one
//! data space that the registers r0 to r31 are not in, and leaves interrupt
//! levels to an interrupt controller. The peripherals of these chips have
//! nothing in common with those of the classic ones either, so they are built
//! apart from them.

pub mod bare;
pub mod cpu;

pub use cpu::{Access, Answer, Bus, Config, Cpu, Protection, Step};
