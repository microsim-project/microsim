//! Microsim's foundation: simulation time and clocks, nets, the event loop
//! with its devices and tasks, and the framework that chip peripherals are
//! written in. Nothing in here knows about any particular chip.
//!
//! The library does no I/O and never looks at the wall clock.

pub mod chip;
pub mod fault;
pub mod finding;
pub mod peripheral;
pub mod sim;
pub mod vcd;

pub use fault::{ComponentFault, Fault, PeripheralFault};
pub use finding::{Component, ComponentId, Finding, FindingKind};
