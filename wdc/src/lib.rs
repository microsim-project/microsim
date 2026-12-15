//! Western Design Center's W65C02S for Microsim: the CPU core, and a
//! board built around it with W65C22s and W65C51Ns.
//!
//! The core follows WDC's W65C02S datasheet of 2022-04-08. Where the
//! datasheet leaves something open, such as the address of a dummy bus
//! cycle, or disagrees with another source, the code says which source it
//! follows and cites the others.
//!
//! [`Cpu`] runs on a [`Bus`] that it reads or writes in every cycle, dummy
//! cycles included, as the chip does. A bus can leave a cycle to whoever runs
//! the core, as for a peripheral's register: the core then stops with
//! [`Step::Waiting`] and carries on with [`Cpu::resume`].
//!
//! A [`Board`] puts the core on a bus with RAM, ROM and peripherals, as a
//! description gives them: [`sbc`] has one. The peripherals are W65C22s,
//! modelled in [`w65c22`], and W65C51Ns, modelled in [`w65c51n`].

pub mod board;
pub mod cpu;
mod execute;
pub mod sbc;
pub mod w65c22;
pub mod w65c51n;

#[cfg(test)]
mod tests;

pub use board::{Board, Config, Processor};
pub use cpu::{Access, Answer, Bus, Cpu, Inputs, Registers, Step};
