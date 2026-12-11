//! Microsim: run unmodified firmware on an emulated microcontroller.
//!
//! The library does no I/O and never looks at the wall clock.

pub mod avr;
pub mod devices;
pub mod fault;
pub mod loader;
pub mod peripheral;
pub mod sim;
pub mod vcd;
