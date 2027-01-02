//! Espressif's ESP-RISC-V CPU as the ESP32-C3 has it, which its manual also
//! calls ESP-RV, a microcontroller around it, and a bare machine with only
//! memory for running programs without a chip around them.
//!
//! The core runs RV32IMC. See [`cpu`] for what it does with the rest, and
//! [`mcu`] for how a chip is built.

mod assist;
pub mod bare;
mod counter;
pub mod cpu;
mod csr;
mod matrix;
pub mod mcu;
mod pmp;
mod trigger;

#[cfg(test)]
mod mcu_tests;
#[cfg(test)]
mod tests;

pub use cpu::{Config, Cpu};
pub use mcu::{Builder, Describe, Mcu, Standalone};
use microsim_core::ComponentFault;

use crate::{Answer, Cycles, Size};

/// What the CPU core needs from the rest of the chip.
///
/// One 32-bit address space for code and data. Accesses are aligned: the core
/// makes a misaligned one of a program from aligned ones.
///
/// The bus answers an access at once when it can, as plain memory does. When
/// something outside the core has to perform it, such as a peripheral or the
/// cache in front of an external flash, the bus answers with an [`Answer::Io`]
/// instead. The instruction then waits, and whoever runs the core performs the
/// access and hands it the result with [`Cpu::resume`]. After a fetch the core
/// asks the bus for it again.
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

    /// How long an access to `addr`, a store or a load, keeps the core's
    /// memory stage busy. One cycle, as for the SRAM, unless the bus says
    /// otherwise.
    fn occupancy(&self, _addr: u32, _stores: bool) -> Occupancy {
        Occupancy::ONE
    }
}

/// How long an access keeps the core's memory stage busy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Occupancy {
    pub cycles: Cycles,
    /// It ends at a cycle that is a multiple of this, as one on a bus with a
    /// slower clock ends at an edge of that.
    pub grid: Cycles,
}

impl Occupancy {
    pub const ONE: Occupancy = Occupancy { cycles: 1, grid: 1 };
}
