//! ATmega328P: memory map and the top-level machine.
//!
//! No peripherals are modelled yet. Every access to the I/O register area
//! behaves like plain memory and is recorded in [`Memory::accesses`].

use super::cpu::{Config, Cpu};
use super::{Bus, Fault};
use crate::loader::{LoadError, Segment};

/// Flash size in 16-bit words (32 KiB).
pub const FLASH_WORDS: usize = 0x4000;
/// First address of SRAM. Everything below is registers and I/O.
pub const RAM_START: u16 = 0x0100;
/// Last address of SRAM.
pub const RAM_END: u16 = 0x08FF;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AccessKind {
    Read,
    Write,
}

/// One access to an I/O register that has no model behind it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Access {
    /// Cycle count at the start of the instruction that made the access.
    pub cycle: u64,
    pub kind: AccessKind,
    pub addr: u16,
    /// The value read, or the register's value after the write.
    pub value: u8,
}

pub struct Memory {
    flash: Vec<u16>,
    data: Vec<u8>,
    /// Log of accesses to unmodelled I/O registers.
    pub accesses: Vec<Access>,
    now: u64,
}

impl Memory {
    fn new() -> Self {
        Memory {
            // Erased flash reads as all ones.
            flash: vec![0xFFFF; FLASH_WORDS],
            data: vec![0; usize::from(RAM_END) + 1],
            accesses: Vec::new(),
            now: 0,
        }
    }

    /// Read data memory without side effects, for tests and debuggers.
    pub fn peek(&self, addr: u16) -> Option<u8> {
        self.data.get(usize::from(addr)).copied()
    }

    fn log(&mut self, kind: AccessKind, addr: u16) {
        if addr < RAM_START {
            let value = self.data[usize::from(addr)];
            self.accesses.push(Access { cycle: self.now, kind, addr, value });
        }
    }

    fn check(addr: u16) -> Result<usize, Fault> {
        if addr <= RAM_END { Ok(usize::from(addr)) } else { Err(Fault::BadDataAddress { addr }) }
    }
}

impl Bus for Memory {
    fn fetch(&mut self, word_addr: u32) -> Result<u16, Fault> {
        self.flash
            .get(word_addr as usize)
            .copied()
            .ok_or(Fault::BadProgramAddress { word_addr })
    }

    fn read(&mut self, addr: u16) -> Result<u8, Fault> {
        let index = Self::check(addr)?;
        self.log(AccessKind::Read, addr);
        Ok(self.data[index])
    }

    fn write(&mut self, addr: u16, value: u8) -> Result<(), Fault> {
        let index = Self::check(addr)?;
        self.data[index] = value;
        self.log(AccessKind::Write, addr);
        Ok(())
    }

    fn write_bit(&mut self, addr: u16, bit: u8, value: bool) -> Result<(), Fault> {
        let index = Self::check(addr)?;
        if value {
            self.data[index] |= 1 << bit;
        } else {
            self.data[index] &= !(1 << bit);
        }
        self.log(AccessKind::Write, addr);
        Ok(())
    }
}

/// Why [`Mcu::run`] returned without a fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// The program reached an instruction that jumps to itself.
    Halted,
    /// The cycle budget ran out first.
    CycleLimit,
}

pub struct Mcu {
    pub cpu: Cpu,
    pub mem: Memory,
    /// CPU clock cycles since reset.
    pub cycles: u64,
}

impl Default for Mcu {
    fn default() -> Self {
        Self::new()
    }
}

impl Mcu {
    pub fn new() -> Self {
        let config = Config { pc_mask: FLASH_WORDS as u32 - 1, sp_reset: RAM_END };
        Mcu { cpu: Cpu::new(config), mem: Memory::new(), cycles: 0 }
    }

    /// Write bytes into flash at a byte address.
    pub fn load_flash(&mut self, addr: u32, bytes: &[u8]) -> Result<(), LoadError> {
        let end = addr as usize + bytes.len();
        if end > FLASH_WORDS * 2 {
            return Err(LoadError::OutOfRange { addr, len: bytes.len() });
        }
        for (i, &byte) in bytes.iter().enumerate() {
            let byte_addr = addr as usize + i;
            let mut word = self.mem.flash[byte_addr / 2].to_le_bytes();
            word[byte_addr % 2] = byte;
            self.mem.flash[byte_addr / 2] = u16::from_le_bytes(word);
        }
        Ok(())
    }

    /// Load a firmware image, as returned by the functions in [`crate::loader`].
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        for segment in segments {
            self.load_flash(segment.addr, &segment.data)?;
        }
        Ok(())
    }

    /// Execute one instruction.
    pub fn step(&mut self) -> Result<(), Fault> {
        self.mem.now = self.cycles;
        let cycles = self.cpu.step(&mut self.mem)?;
        self.cycles += u64::from(cycles);
        Ok(())
    }

    /// Run until the program halts or `max_cycles` more cycles have passed.
    ///
    /// "Halted" means an instruction that jumps to itself, which is how
    /// avr-libc ends a program. Until interrupts are modelled, nothing can
    /// leave such a loop.
    pub fn run(&mut self, max_cycles: u64) -> Result<Stop, Fault> {
        let limit = self.cycles.saturating_add(max_cycles);
        while self.cycles < limit {
            let pc = self.cpu.pc;
            self.step()?;
            if self.cpu.pc == pc {
                return Ok(Stop::Halted);
            }
        }
        Ok(Stop::CycleLimit)
    }
}
