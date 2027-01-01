//! A bare machine: an AVRxt core with flash and SRAM and nothing else.
//!
//! The memories are where the tinyAVR 0- and 1-series has them: SRAM ends at
//! 0x3FFF, and flash is at 0x8000 of the data space too. Everything else in the
//! data space faults, SLEEP does not sleep and WDR does nothing.
//!
//! For running programs, and comparing the core against Microchip's simulator.

use microsim_core::ComponentFault;
use microsim_loader::{LoadError, Segment};

use super::{Access, Answer, Bus, Config, Cpu, Step};
use crate::alu::Cycles;

/// The last address of SRAM. DS40002204A figure 6-1.
pub const RAM_END: u16 = 0x3FFF;
/// Where flash is in the data space. DS40002204A figure 6-1.
pub const FLASH_MAPPED: u16 = 0x8000;

/// The flash and SRAM of a bare machine.
#[derive(Clone, Debug)]
pub struct Memory {
    flash: Vec<u16>,
    ram: Vec<u8>,
}

impl Memory {
    /// The first address of SRAM.
    fn ram_start(&self) -> u16 {
        RAM_END - (self.ram.len() - 1) as u16
    }

    /// Read SRAM without side effects.
    pub fn peek(&self, addr: u16) -> Option<u8> {
        self.ram.get(usize::from(addr.checked_sub(self.ram_start())?)).copied()
    }
}

impl Bus for Memory {
    fn fetch(&mut self, word_addr: u32) -> Result<u16, ComponentFault> {
        let word = self.flash.get(word_addr as usize).copied();
        word.ok_or(ComponentFault::BadProgramAddress { word_addr })
    }

    fn read(&mut self, addr: u16) -> Result<Answer<u8>, ComponentFault> {
        if let Some(value) = self.peek(addr) {
            return Ok(Answer::Now(value));
        }
        let bad = ComponentFault::BadDataAddress { addr: addr.into() };
        let offset = addr.checked_sub(FLASH_MAPPED).ok_or(bad.clone())?;
        self.lpm(offset.into()).map(Answer::Now).map_err(|_| bad)
    }

    fn write(&mut self, addr: u16, value: u8) -> Result<Answer<()>, ComponentFault> {
        let offset = addr.checked_sub(self.ram_start()).map(usize::from);
        let byte = offset.and_then(|offset| self.ram.get_mut(offset));
        *byte.ok_or(ComponentFault::BadDataAddress { addr: addr.into() })? = value;
        Ok(Answer::Now(()))
    }

    fn is_nvm(&self, addr: u16) -> bool {
        addr >= FLASH_MAPPED
    }
}

/// An AVRxt core with flash and SRAM.
#[derive(Clone, Debug)]
pub struct Machine {
    pub cpu: Cpu,
    pub mem: Memory,
}

impl Machine {
    /// A machine with `flash` bytes of erased flash, a power of two up to
    /// 32 KiB, and `ram` bytes of SRAM, up to 2 KiB, that hold 0. It has JMP
    /// and CALL, whatever its size.
    pub fn new(flash: usize, ram: usize) -> Machine {
        assert!(flash.is_power_of_two() && flash <= 0x8000, "flash of {flash} bytes");
        assert!((1..=0x800).contains(&ram), "SRAM of {ram} bytes");
        let mem = Memory { flash: vec![0xFFFF; flash / 2], ram: vec![0; ram] };
        let config = Config {
            pc_mask: (flash / 2 - 1) as u32,
            ram_start: mem.ram_start(),
            ram_end: RAM_END,
            lost_writes: None,
            long_jumps: true,
        };
        Machine { cpu: Cpu::new(config), mem }
    }

    /// Put a program into flash.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        for segment in segments {
            for (addr, &byte) in (segment.addr..).zip(&segment.data) {
                let Some(word) = self.mem.flash.get_mut(addr as usize / 2) else {
                    let len = segment.data.len();
                    return Err(LoadError::OutOfRange { addr: segment.addr, len });
                };
                let mut bytes = word.to_le_bytes();
                bytes[addr as usize % 2] = byte;
                *word = u16::from_le_bytes(bytes);
            }
        }
        Ok(())
    }

    /// Execute one instruction and return how many cycles it took.
    pub fn step(&mut self) -> Result<Cycles, ComponentFault> {
        let mut step = self.cpu.step(&mut self.mem)?;
        loop {
            let access = match step {
                Step::Ran(cycles) => return Ok(cycles),
                Step::Waiting { access, .. } => access,
            };
            let answer = match access {
                Access::Sleep | Access::WatchdogRestart | Access::Lost => Ok(0),
                Access::Read(addr) | Access::Write(addr, _) | Access::WriteBit(addr, ..) => {
                    Err(ComponentFault::BadDataAddress { addr: addr.into() })
                }
            };
            step = self.cpu.resume(&mut self.mem, answer)?;
        }
    }
}
