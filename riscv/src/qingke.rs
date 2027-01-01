//! WCH's QingKe V2A core as the CH32V003 has it, a microcontroller around it,
//! and a bare machine with only flash and RAM for running programs without a
//! chip around them.
//!
//! The core runs RV32EC and WCH's own 16-bit loads and stores, XW. See [`cpu`]
//! for what it does with the rest, [`debug`] for its debug mode, and [`mcu`]
//! for how a chip is built.

pub mod bare;
mod compressed;
pub mod cpu;
mod csr;
pub mod debug;
pub mod mcu;
mod pfic;
mod systick;

#[cfg(test)]
mod debug_tests;
#[cfg(test)]
mod interrupt_tests;
#[cfg(test)]
mod mcu_tests;
#[cfg(test)]
mod tests;

pub use cpu::{Config, Cpu, DEEP_SLEEP};
pub use mcu::{Builder, Describe, Mcu, Standalone};
use microsim_core::ComponentFault;

use crate::{Answer, Cycles, Size};

/// What the CPU core needs from the rest of the chip.
///
/// One 32-bit address space for code and data. Accesses are aligned: the
/// core checks alignment before it asks the bus.
///
/// The bus answers a data access at once when it can, as plain memory
/// such as flash or RAM does. When something outside the core has to
/// perform it, such as a peripheral, the bus answers with an
/// [`Answer::Io`] instead. The instruction then waits, and whoever runs
/// the core performs the access and hands it the result with
/// [`Cpu::resume`]. Fetches never wait.
pub trait Bus {
    /// An access the bus leaves to whoever runs the core.
    type Io;

    /// Read one halfword of an instruction.
    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Self::Io>, ComponentFault>;

    /// Read data, zero-extended to 32 bits.
    ///
    /// `cycle` says in which cycle of the instruction the access happens,
    /// counting from zero.
    fn read(
        &mut self,
        addr: u32,
        size: Size,
        cycle: Cycles,
    ) -> Result<Answer<u32, Self::Io>, ComponentFault>;

    /// Write the low `size` bytes of `value`.
    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
    ) -> Result<Answer<(), Self::Io>, ComponentFault>;
}
