//! A bare machine: a QingKe V2A core with flash and RAM and nothing else.
//!
//! The memories have the sizes and addresses of the CH32V003's. Its 16 KiB of
//! flash are at 0x0800_0000 and, as when it boots from them, at address 0,
//! where the core starts after reset and where `riscv_asm!` links programs. Its
//! 2 KiB of RAM are at 0x2000_0000. CH32V003RM V1.9, section 1.2.
//!
//! For running programs without a chip around the core.

use std::convert::Infallible;

use microsim_core::ComponentFault;
use microsim_loader::{LoadError, Segment};

use super::{Bus, Config, Cpu};
use crate::{Answer, Cycles, Progress, Size};

/// Where the core starts, and where flash is a second time.
pub const BOOT_BASE: u32 = 0x0000_0000;
pub const FLASH_BASE: u32 = 0x0800_0000;
pub const FLASH_SIZE: u32 = 16 * 1024;
pub const RAM_BASE: u32 = 0x2000_0000;
pub const RAM_SIZE: u32 = 2 * 1024;
/// The entries in the vector table of the CH32V003. CH32V003RM V1.9, table 6-1.
pub const VECTORS: u32 = 39;

/// Which memory an access lands in, and the offset into it.
enum Place {
    Flash(usize),
    Ram(usize),
}

/// Where an access of `size` bytes at `addr` lands.
fn place(addr: u32, size: usize) -> Option<Place> {
    let within = |base: u32, len: u32| {
        let offset = addr.checked_sub(base)? as usize;
        (offset + size <= len as usize).then_some(offset)
    };
    within(BOOT_BASE, FLASH_SIZE)
        .or_else(|| within(FLASH_BASE, FLASH_SIZE))
        .map(Place::Flash)
        .or_else(|| within(RAM_BASE, RAM_SIZE).map(Place::Ram))
}

/// The flash and RAM of a bare machine.
pub struct Memory {
    flash: Vec<u8>,
    ram: Vec<u8>,
}

impl Memory {
    fn new() -> Self {
        // Erased flash reads as all ones.
        Memory { flash: vec![0xFF; FLASH_SIZE as usize], ram: vec![0; RAM_SIZE as usize] }
    }

    /// Read without side effects, for tests.
    pub fn peek(&self, addr: u32, size: Size) -> Option<u32> {
        let len = size.bytes() as usize;
        let bytes = match place(addr, len)? {
            Place::Flash(offset) => &self.flash[offset..offset + len],
            Place::Ram(offset) => &self.ram[offset..offset + len],
        };
        Some(bytes.iter().rev().fold(0, |value, byte| value << 8 | u32::from(*byte)))
    }

    /// The whole of RAM.
    pub fn ram(&self) -> &[u8] {
        &self.ram
    }
}

impl Bus for Memory {
    /// Everything is memory on a bare machine.
    type Io = Infallible;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Infallible>, ComponentFault> {
        self.peek(addr, Size::Half)
            .map(|half| Answer::Now(half as u16))
            .ok_or(ComponentFault::BadProgramAddress { word_addr: addr })
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        _: Cycles,
    ) -> Result<Answer<u32, Infallible>, ComponentFault> {
        self.peek(addr, size).map(Answer::Now).ok_or(ComponentFault::BadDataAddress { addr })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: Cycles,
    ) -> Result<Answer<(), Infallible>, ComponentFault> {
        let len = size.bytes() as usize;
        match place(addr, len) {
            Some(Place::Ram(offset)) => {
                self.ram[offset..offset + len].copy_from_slice(&value.to_le_bytes()[..len]);
                Ok(Answer::Now(()))
            }
            // Writing flash takes a flash controller, which a bare machine
            // does not have.
            Some(Place::Flash(_)) => Err(ComponentFault::ReadOnly { addr }),
            None => Err(ComponentFault::BadDataAddress { addr }),
        }
    }
}

/// Why a run returned without a fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// The program reached an instruction that jumps to itself.
    Halted,
    /// The instruction limit was reached first.
    Limit,
    /// The core sleeps in WFI, and SysTick does not wake it.
    Asleep,
}

/// A QingKe V2A with flash and RAM.
pub struct Machine {
    pub cpu: Cpu,
    pub mem: Memory,
    /// Whether an illegal instruction only traps, as on hardware.
    ///
    /// Off by default: then it stops the run with
    /// [`ComponentFault::InvalidOpcode`] after the trap, as firmware that runs
    /// one has almost always gone astray.
    pub allow_illegal: bool,
}

impl Machine {
    /// A machine whose core starts at address 0, with erased flash.
    pub fn new() -> Self {
        let config = Config { reset_vector: BOOT_BASE, vectors: VECTORS, deep_sleep: false };
        Machine { cpu: Cpu::new(config), mem: Memory::new(), allow_illegal: false }
    }

    /// CPU cycles since power-on.
    pub fn cycles(&self) -> u64 {
        self.cpu.now()
    }

    /// Put a firmware image into flash, at either of its addresses.
    ///
    /// Segments outside flash are refused: a program copies its initial
    /// data to RAM itself. This does not reset the core, so tests can patch
    /// flash as they go. [`Machine::reset`] does that.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        for segment in segments {
            let len = segment.data.len();
            let Some(Place::Flash(start)) = place(segment.addr, len) else {
                return Err(LoadError::OutOfRange { addr: segment.addr, len });
            };
            self.mem.flash[start..start + len].copy_from_slice(&segment.data);
        }
        Ok(())
    }

    /// Reset the core. Memory keeps what it has.
    pub fn reset(&mut self) {
        self.cpu.reset();
    }

    /// Take an interrupt, or execute one instruction. Returns the cycles it
    /// took: 0 if the core is asleep.
    ///
    /// A program that asks for a system reset gets one before its next
    /// instruction.
    pub fn step(&mut self) -> Result<Cycles, ComponentFault> {
        if self.cpu.reset_request_take() {
            self.reset();
        }
        match self.cpu.step(&mut self.mem)? {
            Progress::Done(cycles) => Ok(cycles),
            Progress::Asleep => Ok(0),
            Progress::Illegal { cycles, .. } if self.allow_illegal => Ok(cycles),
            Progress::Illegal { pc, opcode, .. } => {
                Err(ComponentFault::InvalidOpcode { pc, opcode })
            }
            Progress::Waiting(never) => match never {},
        }
    }

    /// Run until the program halts, the core sleeps with nothing to wake it, or
    /// `max_steps` instructions have run.
    ///
    /// A program halts where an instruction jumps to itself, also if SysTick
    /// would interrupt it later.
    pub fn run(&mut self, max_steps: u64) -> Result<Stop, ComponentFault> {
        for _ in 0..max_steps {
            let place = (self.cpu.pc, self.cpu.nesting());
            let cycles = self.step()?;
            if self.cpu.sleeping() {
                // It fell asleep in this step, and may wake in the next.
                if cycles != 0 {
                    continue;
                }
                let Some(event) = self.cpu.next_event() else { return Ok(Stop::Asleep) };
                self.cpu.skip_until(event);
                continue;
            }
            if (self.cpu.pc, self.cpu.nesting()) == place {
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
