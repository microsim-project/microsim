//! STM8 support for Microsim: the STM8 CPU core, a bare machine with only
//! flash and RAM for running programs without a chip around it, and the
//! descriptions of the STM8S chips.
//!
//! The core follows the STM8 CPU programming manual, PM0044 rev 3, and the
//! STM8S reference manual, RM0016 rev 14, where that says more. See [`cpu`]
//! for what it does and what it leaves to the chip.

pub mod bare;
pub mod cpu;
mod decode;
mod execute;
pub mod stm8s;

#[cfg(test)]
mod tests;

pub use cpu::{Access, Config, Cpu, Registers, Requests, Sleep, Step, flag};

use microsim_core::Fault;

/// The memory and peripherals around the core.
///
/// The STM8 has a Harvard architecture: the program bus fetches
/// instructions, and the data bus reads and writes data. Both reach the
/// same address space of 16 Mbyte. PM0044 rev 3, section 4.3.
///
/// The bus answers a data access at once when it can, as plain memory
/// such as flash or RAM does. When something outside the core has to
/// perform it, such as a peripheral, the bus answers with [`Answer::Io`]
/// instead. The instruction then waits, and whoever runs the core performs
/// the access and hands it the result with [`Cpu::resume`]. Fetches never
/// wait.
pub trait Bus {
    /// Read a byte of an instruction at `addr`, a 24-bit address.
    fn fetch(&mut self, addr: u32) -> Result<u8, Fault>;

    /// Read a byte of data at `addr`, a 24-bit address.
    fn read(&mut self, addr: u32) -> Result<Answer<u8>, Fault>;

    /// Write a byte of data to `addr`, a 24-bit address.
    fn write(&mut self, addr: u32, value: u8) -> Result<Answer<()>, Fault>;
}

/// How a [`Bus`] answers a data access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Answer<T> {
    /// Done, with this result.
    Now(T),
    /// Not done: whoever runs the core does it, and hands the core the
    /// result with [`Cpu::resume`]. Nothing has happened yet.
    Io,
}
