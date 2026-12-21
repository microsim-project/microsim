//! A bare machine: an STM8 core with flash and RAM and nothing else.
//!
//! 6 KiB of RAM from address 0, where the STM8's RAM starts, and 128 KiB
//! of flash from 0x8000, where the vector table is and where `stm8_asm!`
//! puts programs. SP starts at the end of RAM. The flash reaches into
//! sections 1 and 2, for the far instructions.
//!
//! For running programs and comparing the core against other simulators.
//! Everything else in the address space faults.

use microsim_core::ComponentFault;
use microsim_loader::{LoadError, Segment};

use crate::{Answer, Bus, Config, Cpu, Step};

pub const RAM_BASE: u32 = 0x0000;
pub const RAM_SIZE: u32 = 6 * 1024;
pub const FLASH_BASE: u32 = 0x8000;
pub const FLASH_SIZE: u32 = 128 * 1024;

/// The flash and RAM of a bare machine.
pub struct Memory {
    flash: Vec<u8>,
    ram: Vec<u8>,
}

impl Memory {
    fn new() -> Self {
        // Erased flash reads as 0: erasing writes 0x00. RM0016 rev 14,
        // sections 4.6.2 and 4.6.4.
        Memory { flash: vec![0; FLASH_SIZE as usize], ram: vec![0; RAM_SIZE as usize] }
    }

    /// Where `addr` is: in flash if true, in RAM if false, and the offset.
    fn locate(addr: u32) -> Option<(bool, usize)> {
        if (FLASH_BASE..FLASH_BASE + FLASH_SIZE).contains(&addr) {
            Some((true, (addr - FLASH_BASE) as usize))
        } else if (RAM_BASE..RAM_BASE + RAM_SIZE).contains(&addr) {
            Some((false, (addr - RAM_BASE) as usize))
        } else {
            None
        }
    }

    /// Read without side effects, for tests.
    pub fn peek(&self, addr: u32) -> Option<u8> {
        let (flash, offset) = Self::locate(addr)?;
        Some(if flash { self.flash[offset] } else { self.ram[offset] })
    }

    /// Write RAM or flash, for tests.
    pub fn poke(&mut self, addr: u32, value: u8) {
        match Self::locate(addr) {
            Some((true, offset)) => self.flash[offset] = value,
            Some((false, offset)) => self.ram[offset] = value,
            None => panic!("{addr:#08x} is neither flash nor RAM"),
        }
    }

    /// The whole of RAM.
    pub fn ram(&self) -> &[u8] {
        &self.ram
    }
}

impl Bus for Memory {
    fn fetch(&mut self, addr: u32) -> Result<u8, ComponentFault> {
        self.peek(addr).ok_or(ComponentFault::BadProgramAddress { word_addr: addr })
    }

    fn read(&mut self, addr: u32) -> Result<Answer<u8>, ComponentFault> {
        self.peek(addr).map(Answer::Now).ok_or(ComponentFault::BadDataAddress { addr })
    }

    /// Writing flash takes a flash controller, which a bare machine does
    /// not have.
    fn write(&mut self, addr: u32, value: u8) -> Result<Answer<()>, ComponentFault> {
        match Self::locate(addr) {
            Some((false, offset)) => {
                self.ram[offset] = value;
                Ok(Answer::Now(()))
            }
            Some((true, _)) => Err(ComponentFault::ReadOnly { addr }),
            None => Err(ComponentFault::BadDataAddress { addr }),
        }
    }
}

/// Why a run returned without a fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// The program reached an instruction that jumps to itself.
    Halted,
    /// The core sleeps after WFI or HALT, and no interrupt wakes it.
    Asleep,
    /// The step limit was reached first.
    Limit,
}

/// An STM8 core with flash and RAM.
pub struct Machine {
    pub cpu: Cpu,
    pub mem: Memory,
}

impl Machine {
    /// A machine whose core is about to run the reset vector at 0x8000.
    pub fn new() -> Self {
        let config = Config { sp_reset: (RAM_BASE + RAM_SIZE - 1) as u16, vectors: FLASH_BASE };
        Machine { cpu: Cpu::new(config), mem: Memory::new() }
    }

    /// CPU cycles since power-on.
    pub fn cycles(&self) -> u64 {
        self.cpu.now()
    }

    /// Put a firmware image into flash.
    ///
    /// Segments outside flash are refused: a program copies its initial
    /// data to RAM itself. This does not reset the core, so tests can patch
    /// flash as they go. [`Machine::reset`] does that.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        for segment in segments {
            let len = segment.data.len();
            let start = segment.addr.wrapping_sub(FLASH_BASE) as usize;
            if start + len > FLASH_SIZE as usize {
                return Err(LoadError::OutOfRange { addr: segment.addr, len });
            }
            self.mem.flash[start..start + len].copy_from_slice(&segment.data);
        }
        Ok(())
    }

    /// Reset the core. Memory keeps what it has.
    pub fn reset(&mut self) {
        self.cpu.reset();
    }

    /// Take an interrupt or execute one instruction, and return the cycles
    /// it took: none while the core sleeps.
    ///
    /// An illegal opcode stops the run with [`ComponentFault::InvalidOpcode`].
    /// On hardware it resets the MCU, which a bare machine does not model.
    pub fn step(&mut self) -> Result<u32, ComponentFault> {
        match self.cpu.step(&mut self.mem)? {
            Step::Ran(cycles) | Step::Entered { cycles, .. } => Ok(cycles),
            Step::Asleep => Ok(0),
            Step::Illegal { pc, opcode } => Err(ComponentFault::InvalidOpcode { pc, opcode }),
            Step::Waiting { .. } => unreachable!("a bare machine answers every access at once"),
        }
    }

    /// Run until the program halts or sleeps with nothing to wake it, or
    /// `max_steps` steps have run.
    pub fn run(&mut self, max_steps: u64) -> Result<Stop, ComponentFault> {
        for _ in 0..max_steps {
            if self.cpu.sleeping().is_some() && self.cpu.next_interrupt().is_none() {
                return Ok(Stop::Asleep);
            }
            let at = self.cpu.registers().pc;
            self.step()?;
            if self.cpu.registers().pc == at {
                return Ok(Stop::Halted);
            }
        }
        Ok(Stop::Limit)
    }
}

impl Default for Machine {
    fn default() -> Self {
        Self::new()
    }
}
