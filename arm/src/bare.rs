//! A bare machine: a Cortex-M0+ with flash and RAM and nothing else, laid
//! out like an STM32C031: 32 KiB of flash at 0x0800_0000, also visible at
//! address 0, and 12 KiB of RAM at 0x2000_0000.
//!
//! For running programs and comparing the core against other emulators.

use microsim_core::Fault;
use microsim_loader::{LoadError, Segment};

use crate::{Bus, Config, Cpu, Cycles, Size};

pub const FLASH_BASE: u32 = 0x0800_0000;
pub const FLASH_SIZE: u32 = 32 * 1024;
pub const RAM_BASE: u32 = 0x2000_0000;
pub const RAM_SIZE: u32 = 12 * 1024;

pub struct Memory {
    flash: Vec<u8>,
    ram: Vec<u8>,
}

impl Memory {
    fn new() -> Self {
        // Erased flash reads as all ones.
        Memory { flash: vec![0xFF; FLASH_SIZE as usize], ram: vec![0; RAM_SIZE as usize] }
    }

    /// Where an access of `size` at `addr` lands: flash or RAM, and the
    /// offset into it.
    fn locate(&self, addr: u32, size: Size) -> Option<(bool, usize)> {
        let end = |base: u32, len: u32| addr >= base && addr - base + size.bytes() <= len;
        if end(0, FLASH_SIZE) {
            Some((true, addr as usize))
        } else if end(FLASH_BASE, FLASH_SIZE) {
            Some((true, (addr - FLASH_BASE) as usize))
        } else if end(RAM_BASE, RAM_SIZE) {
            Some((false, (addr - RAM_BASE) as usize))
        } else {
            None
        }
    }

    /// Read without side effects, for tests.
    pub fn peek(&self, addr: u32, size: Size) -> Option<u32> {
        let (flash, offset) = self.locate(addr, size)?;
        let bytes = if flash { &self.flash } else { &self.ram };
        let mut value = 0;
        for i in (0..size.bytes() as usize).rev() {
            value = value << 8 | u32::from(bytes[offset + i]);
        }
        Some(value)
    }

    /// The whole of RAM.
    pub fn ram(&self) -> &[u8] {
        &self.ram
    }
}

impl Bus for Memory {
    fn fetch(&mut self, addr: u32) -> Result<u16, Fault> {
        self.peek(addr, Size::Half).map(|half| half as u16).ok_or(Fault::BadProgramAddress { word_addr: addr })
    }

    fn read(&mut self, addr: u32, size: Size, _: Cycles) -> Result<u32, Fault> {
        self.peek(addr, size).ok_or(Fault::BadDataAddress { addr })
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, _: Cycles) -> Result<(), Fault> {
        match self.locate(addr, size) {
            Some((false, offset)) => {
                for i in 0..size.bytes() as usize {
                    self.ram[offset + i] = (value >> (8 * i)) as u8;
                }
                Ok(())
            }
            // Writing flash takes the flash controller, which a bare
            // machine does not have.
            _ => Err(Fault::BadDataAddress { addr }),
        }
    }
}

/// Why a run returned without a fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// The program reached an instruction that branches to itself.
    Halted,
    /// The instruction limit was reached first.
    Limit,
    /// The core is asleep, and nothing on a bare machine can wake it.
    Asleep,
}

pub struct Machine {
    pub cpu: Cpu,
    pub mem: Memory,
    /// CPU cycles since reset.
    pub cycles: u64,
}

impl Machine {
    /// A machine with the fast multiplier, as ST builds the core.
    // TODO: confirm in ST's documentation which multiplier the STM32C0
    // has; the Cortex-M0+ comes with either.
    pub fn new() -> Self {
        Machine { cpu: Cpu::new(Config { multiply_cycles: 1 }), mem: Memory::new(), cycles: 0 }
    }

    /// Put a firmware image into flash. Segments for RAM are refused: a
    /// program copies its initial data there itself.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        for segment in segments {
            let len = segment.data.len();
            let out_of_range = LoadError::OutOfRange { addr: segment.addr, len };
            let start = match segment.addr {
                addr if addr >= FLASH_BASE => addr - FLASH_BASE,
                addr => addr,
            } as usize;
            if start + len > FLASH_SIZE as usize {
                return Err(out_of_range);
            }
            self.mem.flash[start..start + len].copy_from_slice(&segment.data);
        }
        Ok(())
    }

    /// Reset the core from the vector table.
    pub fn reset(&mut self) -> Result<(), Fault> {
        self.cycles = 0;
        self.cpu.reset(&mut self.mem)
    }

    /// Execute one instruction.
    pub fn step(&mut self) -> Result<(), Fault> {
        self.cycles += u64::from(self.cpu.step(&mut self.mem)?);
        Ok(())
    }

    /// Run until the program halts or `max_instructions` have run.
    pub fn run(&mut self, max_instructions: u64) -> Result<Stop, Fault> {
        for _ in 0..max_instructions {
            let at = self.cpu.pc;
            self.step()?;
            if self.cpu.sleeping {
                return Ok(Stop::Asleep);
            }
            if self.cpu.pc == at {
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
