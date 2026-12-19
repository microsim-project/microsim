//! Digital logic, written as `async` processes on pins: the pins, gates and
//! other building blocks that parts are made of.
//!
//! A part is a task that waits for edges on its input pins and drives its
//! output pins, much as a process in VHDL or an `always` block in Verilog
//! does. A D flip-flop with an asynchronous reset:
//!
//! ```
//! # use microsim_core::sim::net::Resistances;
//! # use microsim_core::sim::{Sim, Time, first};
//! # use microsim_logic::{In, Out};
//! # let mut sim = Sim::new();
//! # let [d, clk, rst_n, q] = ["D", "CLK", "RST_N", "Q"].map(|name| sim.add_net(name));
//! let u1 = sim.add_component("U1", None);
//! let mut u1 = sim.build(u1);
//! let (d, clk, rst_n) = (In::new(&u1, d), In::new(&u1, clk), In::new(&u1, rst_n));
//! let mut q = Out::delayed(&mut u1, q, Time::from_ns(15), Resistances::PLACEHOLDER);
//! u1.spawn(move |_| async move {
//!     loop {
//!         match first([clk.rising(), rst_n.falling()]).await {
//!             (0, ()) => q.set(d.is_high()),
//!             _ => q.set(false),
//!         }
//!     }
//! });
//! ```
//!
//! Pins are handles: `Copy`, `Send`, and only usable inside a running task
//! of the simulation they were made for, like everything else a task
//! holds.
//!
//! # Delays
//!
//! An output made with [`Out::delayed`] changes some time after it is told
//! to, as the output of a real gate does. The delay is inertial: a change
//! that is overtaken by another before it happens never happens, so a pulse
//! shorter than the delay does not get through.
//!
//! # Unknown levels
//!
//! A net can float, because nothing drives it, or be driven to a level
//! nobody knows, such as a register's before it is first loaded: see
//! [`microsim_core::sim::net`]. Combinational logic made with [`gate`]
//! passes either on as a level nobody knows: while any input is not a
//! plain 0 or 1, its output is driven to an unknown level. This is more
//! pessimistic than a real gate, whose output an AND with one low input
//! would settle.
//!
//! A part that samples an input, such as a flip-flop on its clock edge,
//! reads either as low and reports a finding:
//! [`FloatingInput`](microsim_core::FindingKind::FloatingInput) or
//! [`UnknownInput`](microsim_core::FindingKind::UnknownInput). Unknowns are
//! found where a value is used, not every time one passes through a gate
//! while the board settles.
//!
//! # Building blocks
//!
//! Besides pins and [`gate`], the crate has what logic chips share:
//! [`decoder`]s, 3-state [`buffer`]s, the [`bits`] of registers that may
//! not be known, and [`check`]s of input timing. Parts on a bus share its
//! protocol: [`i2c`] for I²C, [`onewire`] for 1-Wire and [`spi`] for SPI,
//! each with a bench that stands in for the controller, and [`usb`] for
//! USB. [`testing`] has benches that test a part at its pins. The parts
//! themselves, such as the 74HC595, are in `microsim-parts`.

pub mod bits;
pub mod buffer;
pub mod check;
pub mod decoder;
mod gate;
pub mod i2c;
pub mod onewire;
pub mod package;
mod pin;
pub mod spi;
pub mod testing;
pub mod usb;

pub use gate::{OneInput, ThreeInputs, TwoInputs, gate};
pub use pin::{Delays, Edge, In, Out};

#[cfg(test)]
mod tests;
