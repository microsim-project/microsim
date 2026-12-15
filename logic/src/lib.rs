//! Digital logic, written as `async` processes on pins.
//!
//! A part is a task that waits for edges on its input pins and drives its
//! output pins, much as a process in VHDL or an `always` block in Verilog
//! does. A D flip-flop with an asynchronous reset:
//!
//! ```
//! # use microsim_core::sim::{Sim, Time, first};
//! # use microsim_logic::{In, Out};
//! # let mut sim = Sim::new();
//! # let [d, clk, rst_n, q] = ["D", "CLK", "RST_N", "Q"].map(|name| sim.add_net(name));
//! let (d, clk, rst_n) = (In::new(&sim, d), In::new(&sim, clk), In::new(&sim, rst_n));
//! let mut q = Out::delayed(&mut sim, q, Time::from_ns(15));
//! sim.spawn(move |_| async move {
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
//! A floating input stands for a level nobody knows. Combinational logic
//! made with [`gate`] passes that on: while any input floats, its output
//! floats too. This is more pessimistic than a real gate, whose output an
//! AND with one low input would settle. A part that samples an input, such
//! as a flip-flop on its clock edge, reads a floating level as low and
//! reports a [`FloatingInput`](microsim_core::FindingKind::FloatingInput)
//! finding. Unknowns are found where a value is used, not every time one
//! passes through a gate while the board settles.

mod gate;
mod pin;

pub use gate::gate;
pub use pin::{Edge, In, Out};

#[cfg(test)]
mod tests;
