//! Conditions the emulator refuses to guess its way past.

use std::fmt;

use crate::sim::Time;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fault {
    /// The word at `pc` is not an instruction of this CPU.
    /// For a 32-bit instruction, `opcode` has the first halfword in its
    /// upper half.
    InvalidOpcode { pc: u32, opcode: u32 },
    /// A real instruction that the emulator does not model yet.
    Unsupported { pc: u32, what: &'static str },
    /// The architecture does not say what the instruction at `pc` does.
    Unpredictable { pc: u32, what: &'static str },
    /// The CPU raised a HardFault, and the machine is set to stop rather
    /// than run the handler.
    HardFault { pc: u32, why: &'static str },
    /// A fault where no handler can run, such as inside the HardFault
    /// handler. The core stops, as it does on hardware.
    Lockup { pc: u32, why: &'static str },
    /// Firmware asked a peripheral for something the emulator does not model
    /// yet. Stopping is better than carrying on with wrong behaviour.
    Unmodelled { what: &'static str },
    /// A data access outside implemented memory.
    BadDataAddress { addr: u32 },
    /// A program memory access outside flash.
    BadProgramAddress { word_addr: u32 },
    /// Devices kept waking each other without time advancing: a loop with
    /// no delay in it.
    Oscillation { time: Time },
}

impl fmt::Display for Fault {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Fault::InvalidOpcode { pc, opcode } => {
                write!(f, "invalid opcode {opcode:#06x} at {pc:#06x}")
            }
            Fault::Unsupported { pc, what } => {
                write!(f, "{what} at {pc:#06x} is not modelled yet")
            }
            Fault::Unpredictable { pc, what } => {
                write!(f, "{what} at {pc:#06x}: the architecture leaves this unpredictable")
            }
            Fault::HardFault { pc, why } => write!(f, "HardFault at {pc:#06x}: {why}"),
            Fault::Lockup { pc, why } => write!(f, "lockup at {pc:#06x}: {why}"),
            Fault::Unmodelled { what } => write!(f, "{what} is not modelled yet"),
            Fault::BadDataAddress { addr } => {
                write!(f, "data access outside memory at {addr:#06x}")
            }
            Fault::BadProgramAddress { word_addr } => {
                write!(f, "program memory access outside flash at word address {word_addr:#06x}")
            }
            Fault::Oscillation { time } => {
                write!(f, "the simulation did not settle at {time}: devices keep waking each other")
            }
        }
    }
}

impl std::error::Error for Fault {}
