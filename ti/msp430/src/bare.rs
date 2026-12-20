//! A bare machine: an MSP430 CPU with RAM and flash and nothing else.
//!
//! RAM from 0200h to 3FFFh, where the MSP430's RAM starts, SLAU144K section
//! 1.4.2, and flash from 4000h to 0FFFFh, where the vectors are and where
//! `msp430_asm!` puts programs. Erased flash reads as 0FFh.
//!
//! For running programs and comparing the core against other simulators.
//! Everything else in the address space faults.

use microsim_core::ComponentFault;
use microsim_loader::{LoadError, Segment};

use crate::{Answer, Bus, Cpu, Step, Width};

pub const RAM_BASE: u32 = 0x0200;
pub const RAM_SIZE: u32 = 0x4000 - RAM_BASE;
pub const FLASH_BASE: u32 = 0x4000;
pub const FLASH_SIZE: u32 = 0x1_0000 - FLASH_BASE;

/// The RAM and flash of a bare machine.
pub struct Memory {
    ram: Vec<u8>,
    flash: Vec<u8>,
}

impl Memory {
    fn new() -> Self {
        // Erased flash reads as 1s. SLAU144K section 7.3.2.
        Memory { ram: vec![0; RAM_SIZE as usize], flash: vec![0xFF; FLASH_SIZE as usize] }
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

    /// Read a byte without side effects, for tests.
    pub fn peek(&self, addr: u32) -> Option<u8> {
        let (flash, offset) = Self::locate(addr)?;
        Some(if flash { self.flash[offset] } else { self.ram[offset] })
    }

    /// Read a word without side effects, for tests.
    pub fn peek_word(&self, addr: u32) -> Option<u16> {
        Some(u16::from_le_bytes([self.peek(addr)?, self.peek(addr + 1)?]))
    }

    /// Write a byte of RAM or flash, for tests.
    pub fn poke(&mut self, addr: u32, value: u8) {
        match Self::locate(addr) {
            Some((true, offset)) => self.flash[offset] = value,
            Some((false, offset)) => self.ram[offset] = value,
            None => panic!("{addr:#06x} is neither flash nor RAM"),
        }
    }

    /// The whole of RAM.
    pub fn ram(&self) -> &[u8] {
        &self.ram
    }
}

impl Bus for Memory {
    /// Flash and RAM fill the address space above the peripherals.
    fn fetch(&mut self, addr: u32) -> Result<Option<u16>, ComponentFault> {
        Ok(self.peek_word(addr))
    }

    fn read(&mut self, addr: u32, width: Width) -> Result<Answer<u16>, ComponentFault> {
        let value = match width {
            Width::Byte => self.peek(addr).map(u16::from),
            Width::Word => self.peek_word(addr),
        };
        value.map(Answer::Now).ok_or(ComponentFault::BadDataAddress { addr })
    }

    /// Writing flash takes a flash controller, which a bare machine does
    /// not have.
    fn write(&mut self, addr: u32, width: Width, value: u16) -> Result<Answer<()>, ComponentFault> {
        let bytes = match width {
            Width::Byte => 1,
            Width::Word => 2,
        };
        for (n, byte) in value.to_le_bytes().into_iter().take(bytes).enumerate() {
            let at = addr + n as u32;
            match Self::locate(at) {
                Some((false, offset)) => self.ram[offset] = byte,
                Some((true, _)) => return Err(ComponentFault::ReadOnly { addr: at }),
                None => return Err(ComponentFault::BadDataAddress { addr: at }),
            }
        }
        Ok(Answer::Now(()))
    }
}

/// Why a run returned without a fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// The program reached an instruction that jumps to itself.
    Halted,
    /// The CPU is off, and no interrupt wakes it.
    Asleep,
    /// The reset vector is 0FFFFh, which disables the device.
    Disabled,
    /// The program fetched an instruction from 0h to 01FFh, which causes a
    /// PUC. A bare machine has nothing to reset.
    FetchReset,
    /// The step limit was reached first.
    Limit,
}

/// What a step came to, on a bare machine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stepped {
    /// It took this many cycles: none while the CPU is off.
    Cycles(u32),
    Disabled,
    FetchReset,
}

/// An MSP430 CPU with RAM and flash.
pub struct Machine {
    pub cpu: Cpu,
    pub mem: Memory,
}

impl Machine {
    /// A machine whose core is about to load the PC from the reset vector.
    pub fn new() -> Self {
        Machine { cpu: Cpu::new(), mem: Memory::new() }
    }

    /// MCLK's cycles since power-on.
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

    /// Start, take an interrupt or execute one instruction.
    ///
    /// A word that is no instruction stops the run with
    /// [`ComponentFault::InvalidOpcode`].
    pub fn step(&mut self) -> Result<Stepped, ComponentFault> {
        match self.cpu.step(&mut self.mem)? {
            Step::Started(cycles) | Step::Ran(cycles) | Step::Entered { cycles, .. } => {
                Ok(Stepped::Cycles(cycles))
            }
            Step::Asleep => Ok(Stepped::Cycles(0)),
            Step::Disabled => Ok(Stepped::Disabled),
            Step::FetchReset { .. } => Ok(Stepped::FetchReset),
            Step::Illegal { pc, opcode } => {
                Err(ComponentFault::InvalidOpcode { pc: u32::from(pc), opcode: u32::from(opcode) })
            }
            Step::Waiting { .. } => unreachable!("a bare machine answers every access at once"),
        }
    }

    /// Run until the program halts, sleeps with nothing to wake it, or
    /// stops otherwise, or `max_steps` steps have run.
    pub fn run(&mut self, max_steps: u64) -> Result<Stop, ComponentFault> {
        for _ in 0..max_steps {
            if self.cpu.sleeping() && self.cpu.next_interrupt().is_none() {
                return Ok(Stop::Asleep);
            }
            let at = self.cpu.registers().pc();
            match self.step()? {
                Stepped::Disabled => return Ok(Stop::Disabled),
                Stepped::FetchReset => return Ok(Stop::FetchReset),
                Stepped::Cycles(_) => {}
            }
            if self.cpu.registers().pc() == at && !self.cpu.sleeping() {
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
