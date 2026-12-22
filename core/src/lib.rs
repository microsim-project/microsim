//! Microsim's foundation: simulation time and clocks, nets, the event loop
//! with its devices and tasks, and the framework that chip peripherals are
//! written in. Nothing in here knows about any particular chip.
//!
//! The library does no I/O and never looks at the wall clock.
//!
//! # Concepts
//!
//! ## Simulation and time
//!
//! A [`Sim`](sim::Sim) is one simulation. It owns the timeline, the nets of
//! the board and everything that acts on them, and runs them until a
//! deadline, a fault or nothing is left to do.
//!
//! A [`Time`](sim::Time) is a point on the timeline, which starts at zero. A
//! [`Clock`](sim::Clock) turns a chip's cycles into times. A [`Frequency`]
//! and a [`Voltage`] are exact too, as datasheets give them.
//!
//! ## Nets
//!
//! A net is a wire of the board. Whatever puts a level on it holds a driver
//! and says what it [drives](sim::net::Drive). The net resolves its drivers
//! into one [level](sim::net::Level), and keeps every change for waveform
//! output in [`vcd`].
//!
//! ## Components
//!
//! A [`Component`] is a part on the board, such as U1, a 74HC595. Whatever
//! acts is built in one, through a [`Builder`](sim::Builder), so that faults
//! and findings name it.
//!
//! A [`Part`] is the outside view of what was placed, the same for every
//! kind: its component, its name, and the nets of its pins.
//!
//! A part acts through its [pins](pin): an [`In`](pin::In) reads a net and an
//! [`Out`](pin::Out) drives one. A [`Package`](package::Package) says how many
//! pins it has and which supply it.
//!
//! ## Tasks and devices
//!
//! A task is behaviour written as `async` code, such as a part or a test's
//! script: see [`sim::task`]. It waits for a time, for a net to change or for
//! a [`Signal`](sim::Signal).
//!
//! A [`Device`](sim::Device) acts as a state machine instead: the simulation
//! polls it at the times it asks for. A [`Cpu`](sim::Cpu) is a device that
//! executes code. It runs ahead on a timeline of its own, and waits for the
//! simulation when it reaches outside itself.
//!
//! ## Chips
//!
//! A [`Machine`](chip::Machine) is a microcontroller as a CPU: a
//! [`Core`](chip::Core), its [`Memory`](chip::Memory), and the
//! [`Chip`](chip::Chip) around them with its clock and peripherals. A CPU
//! crate implements the core and its memory, and the machine does the rest.
//! [`Standalone`](chip::Standalone) puts one chip in a simulation of its own,
//! for tests.
//!
//! ## Peripherals
//!
//! A peripheral is registers on a chip's bus. Most are a struct of
//! [`Registers`](peripheral::task::Registers) and an `async` function for
//! what happens over time, which [`Async`](peripheral::task::Async) runs. One
//! with nothing to do over time implements
//! [`Peripheral`](peripheral::Peripheral) directly.
//!
//! ## Faults and findings
//!
//! A [`Fault`] stops a run. It is something the simulation will not guess its
//! way past, such as a short circuit, or firmware touching a register that is
//! not modelled.
//!
//! A [`Finding`] is something that works by luck on hardware, if at all, such
//! as reading an input that nothing drives. It stops a run as a fault does,
//! unless the simulation allows its kind.

pub mod chip;
pub mod fault;
pub mod finding;
pub mod package;
pub mod param;
pub mod part;
pub mod peripheral;
pub mod pin;
pub mod sim;
pub mod units;
pub mod vcd;

pub use fault::{ComponentFault, Fault, PeripheralFault};
pub use finding::{Component, ComponentId, Finding, FindingKind};
pub use part::Part;
pub use units::{Frequency, Voltage};
