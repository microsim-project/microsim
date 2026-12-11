//! ARM Cortex-M0+ support for Microsim: the CPU core (ARMv6-M, Thumb
//! instruction set), and a bare machine with only flash and RAM for
//! running programs without a chip around them.
//!
//! The core includes its own registers at 0xE000_E000: the NVIC, SysTick
//! and the System Control Block, in [`scs`].

use microsim_core::Fault;

pub mod bare;
pub mod cpu;
pub mod scs;

#[cfg(test)]
mod exception_tests;
#[cfg(test)]
mod tests;

pub use cpu::{Config, Cpu, Cycles};

/// The size of a data access.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Size {
    Byte,
    Half,
    Word,
}

impl Size {
    pub fn bytes(self) -> u32 {
        match self {
            Size::Byte => 1,
            Size::Half => 2,
            Size::Word => 4,
        }
    }
}

/// What the CPU core needs from the rest of the chip.
///
/// One 32-bit address space for code and data. Accesses are aligned: the
/// core checks alignment before it asks the bus.
pub trait Bus {
    /// Read one halfword of an instruction.
    fn fetch(&mut self, addr: u32) -> Result<u16, Fault>;

    /// Read data, zero-extended to 32 bits.
    ///
    /// `cycle` says in which cycle of the instruction the access happens,
    /// counting from zero.
    fn read(&mut self, addr: u32, size: Size, cycle: Cycles) -> Result<u32, Fault>;

    /// Write the low `size` bytes of `value`.
    fn write(&mut self, addr: u32, size: Size, value: u32, cycle: Cycles) -> Result<(), Fault>;
}
