//! Digital logic, written as `async` processes on pins: the pins and gates
//! that parts are made of, and the 74-series logic chips.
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
//! # Logic chips
//!
//! The 74-series and 4000-series chips are written from their datasheets,
//! which the documentation and tests of each cite: the gates [`hc00`],
//! [`hc04`], [`hc08`], [`hc32`] and [`hc86`], and [`ls00`], [`ls02`],
//! [`ls04`], [`ls08`], [`ls32`] and [`ls86`], the flip-flops [`hc74`] and
//! [`ls273`], the latches [`hc573`], the decoders [`hc138`], [`hc154`],
//! [`ls138`] and [`ls139`], the data selectors [`ls157`], the adder
//! [`ls283`], the buffers [`hc244`] and transceivers [`hc245`] and
//! [`ls245`], the shift registers [`hc165`], parallel in, and [`hc595`],
//! parallel out, and the decade counter [`cd4017`]. Other parts, such as
//! memories and sensors, are in `microsim-parts`.

mod bits;
mod buffer;
pub mod cd4017;
mod check;
mod decoder;
mod gate;
pub mod hc00;
pub mod hc04;
pub mod hc08;
pub mod hc138;
pub mod hc154;
pub mod hc165;
pub mod hc244;
pub mod hc245;
pub mod hc32;
pub mod hc573;
pub mod hc595;
pub mod hc74;
pub mod hc86;
pub mod ls00;
pub mod ls02;
pub mod ls04;
pub mod ls08;
pub mod ls138;
pub mod ls139;
pub mod ls157;
pub mod ls245;
pub mod ls273;
pub mod ls283;
pub mod ls32;
pub mod ls86;
mod pin;

pub use gate::{OneInput, TwoInputs, gate};
pub use pin::{Delays, Edge, In, Out};

#[cfg(test)]
mod testing;
#[cfg(test)]
mod tests;
