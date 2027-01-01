//! RISC-V support for Microsim.
//!
//! Each core is a type of its own, in a module of its own: [`hazard3`] has the
//! Hazard3 of the RP2350, [`qingke`] the QingKe V2A of the CH32V003, and
//! [`esp_rv`] the ESP-RISC-V CPU of the ESP32-C3. What the cores have in common
//! is shared as functions.
//!
//! Each core needs the feature with the name of its module, with `esp-rv` for
//! `esp_rv`. None is on by default.

#![cfg_attr(
    not(all(feature = "esp-rv", feature = "hazard3", feature = "qingke")),
    allow(dead_code, reason = "the shared modules have what only some of the cores use")
)]

pub use microsim_core::peripheral::Size;

mod alu;
mod compressed;
mod encoding;
#[cfg(feature = "esp-rv")]
pub mod esp_rv;
#[cfg(feature = "hazard3")]
pub mod hazard3;
#[cfg(feature = "qingke")]
pub mod qingke;

/// CPU cycles taken by an instruction.
pub type Cycles = u32;

/// How far an instruction got.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Progress<Io> {
    /// Done, in this many cycles.
    Done(Cycles),
    /// The instruction at `pc` was the illegal instruction `opcode`, its 16
    /// or 32 bits. The core took the illegal-instruction exception, in
    /// `cycles` cycles, as hardware does. Firmware that runs one has almost
    /// always gone astray, so whoever runs the core reports it.
    Illegal { pc: u32, opcode: u32, cycles: Cycles },
    /// Waiting for this access, which the bus left to whoever runs the
    /// core. The core's `resume` finishes the instruction with its result.
    Waiting(Io),
    /// Asleep in WFI, with nothing to wake the core. Time passes with the
    /// core's `skip_until`.
    Asleep,
}

/// How a core's bus answers a data access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Answer<T, Io> {
    /// Done, with this result.
    Now(T),
    /// Not done: whoever runs the core does it. Nothing has happened yet.
    Io(Io),
}
