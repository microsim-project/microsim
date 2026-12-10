//! AVR (8-bit megaAVR) support.

use std::fmt;

pub mod atmega328p;
pub mod cpu;
pub mod gpio;
pub mod timer0;
pub mod usart;

#[cfg(test)]
mod asm;
#[cfg(test)]
mod tests;

pub use cpu::{Cpu, Cycles};

/// What the CPU core needs from the rest of the chip.
///
/// AVR has two address spaces: program memory, addressed in 16-bit words, and
/// data memory, addressed in bytes. The CPU handles the parts of data memory
/// that live inside the core (r0..r31, SP and SREG) and never passes those
/// addresses to the bus.
pub trait Bus {
    /// Read one word of program memory.
    fn fetch(&mut self, word_addr: u32) -> Result<u16, Fault>;

    /// Read one byte of data memory.
    ///
    /// `cycle` says in which cycle of the instruction the access happens,
    /// counting from zero. A read sees the state during that cycle. A write
    /// takes effect at the clock edge that ends it.
    fn read(&mut self, addr: u16, cycle: Cycles) -> Result<u8, Fault>;

    /// Write one byte of data memory.
    fn write(&mut self, addr: u16, value: u8, cycle: Cycles) -> Result<(), Fault>;

    /// Change a single bit of an I/O register, as SBI and CBI do.
    ///
    /// This is separate from `write` because on this chip family SBI and CBI
    /// affect only the addressed bit. A read-modify-write of the whole byte
    /// would wrongly clear other flags that clear when written with 1.
    fn write_bit(&mut self, addr: u16, bit: u8, value: bool, cycle: Cycles) -> Result<(), Fault>;

    /// The CPU executed SLEEP. Returns whether it should actually stop,
    /// which depends on the chip's sleep-enable bit.
    fn sleep(&mut self) -> Result<bool, Fault>;
}

/// A condition the emulator refuses to guess its way past.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// The word at `pc` is not an instruction of this CPU.
    InvalidOpcode { pc: u32, opcode: u16 },
    /// A real instruction that the emulator does not model yet.
    Unsupported { pc: u32, what: &'static str },
    /// Firmware asked a peripheral for something the emulator does not model
    /// yet. Stopping is better than carrying on with wrong behaviour.
    Unmodelled { what: &'static str },
    /// A data access outside implemented memory.
    BadDataAddress { addr: u16 },
    /// A program memory access outside flash.
    BadProgramAddress { word_addr: u32 },
}

impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Fault::InvalidOpcode { pc, opcode } => {
                write!(f, "invalid opcode {opcode:#06x} at word address {pc:#06x}")
            }
            Fault::Unsupported { pc, what } => {
                write!(f, "{what} at word address {pc:#06x} is not modelled yet")
            }
            Fault::Unmodelled { what } => write!(f, "{what} is not modelled yet"),
            Fault::BadDataAddress { addr } => {
                write!(f, "data access outside memory at {addr:#06x}")
            }
            Fault::BadProgramAddress { word_addr } => {
                write!(f, "program memory access outside flash at word address {word_addr:#06x}")
            }
        }
    }
}

impl std::error::Error for Fault {}
