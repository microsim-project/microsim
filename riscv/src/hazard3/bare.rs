//! A bare machine: a Hazard3 core with flash and RAM and nothing else.
//!
//! 64 KiB of flash at address 0, where the core starts after reset and
//! where `riscv_asm!` links programs, and 64 KiB of RAM at 0x2000_0000,
//! where the RP2350's SRAM starts.
//!
//! Its global exclusive monitor follows the RP2350's, for one core and no
//! DMA: RAM has exclusive support and flash has none. The core's unblock
//! signal, which h3.unblock sends, goes back to itself, as on the RP2350.
//! RP2350 datasheet f6dffdf503a8, section 3.4.
//!
//! For running programs and comparing the core against Hazard3 itself.

use std::convert::Infallible;

use microsim_core::ComponentFault;
use microsim_loader::{LoadError, Segment};

use super::{Answer, Bus, Config, Cpu, Cycles, Exclusive, Progress};
use crate::Size;

pub const FLASH_BASE: u32 = 0x0000_0000;
pub const FLASH_SIZE: u32 = 64 * 1024;
pub const RAM_BASE: u32 = 0x2000_0000;
pub const RAM_SIZE: u32 = 64 * 1024;

/// The size of a reservation granule, which an exclusive read reserves.
///
/// RP2350 datasheet f6dffdf503a8, section 2.1.6.1.
const GRANULE: u32 = 16;

/// The flash and RAM of a bare machine.
pub struct Memory {
    flash: Vec<u8>,
    ram: Vec<u8>,
    /// The granule the core holds a reservation for, if any.
    reservation: Option<u32>,
}

impl Memory {
    fn new() -> Self {
        Memory {
            // Erased flash reads as all ones.
            flash: vec![0xFF; FLASH_SIZE as usize],
            ram: vec![0; RAM_SIZE as usize],
            reservation: None,
        }
    }

    /// Whether the word at `addr` is in RAM, where exclusive accesses
    /// are supported.
    fn exclusive_support(&self, addr: u32) -> bool {
        matches!(self.locate(addr, Size::Word), Some((false, _)))
    }

    /// Where an access of `size` at `addr` lands: flash or RAM, and the
    /// offset into it.
    fn locate(&self, addr: u32, size: Size) -> Option<(bool, usize)> {
        let within = |base: u32, len: u32| addr >= base && addr - base + size.bytes() <= len;
        if within(FLASH_BASE, FLASH_SIZE) {
            Some((true, (addr - FLASH_BASE) as usize))
        } else if within(RAM_BASE, RAM_SIZE) {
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

    fn store(&mut self, addr: u32, size: Size, value: u32) -> Result<(), ComponentFault> {
        match self.locate(addr, size) {
            Some((false, offset)) => {
                for i in 0..size.bytes() as usize {
                    self.ram[offset + i] = (value >> (8 * i)) as u8;
                }
                Ok(())
            }
            // Writing flash takes a flash controller, which a bare machine
            // does not have.
            Some((true, _)) => Err(ComponentFault::ReadOnly { addr }),
            None => Err(ComponentFault::BadDataAddress { addr }),
        }
    }
}

impl Bus for Memory {
    /// Everything is memory on a bare machine.
    type Io = Infallible;

    fn fetch(&mut self, addr: u32) -> Result<u16, ComponentFault> {
        self.peek(addr, Size::Half)
            .map(|half| half as u16)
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
        self.store(addr, size, value).map(Answer::Now)
    }

    /// An exclusive read of RAM reserves its granule. One elsewhere
    /// reserves nothing, and ends the reservation the core held.
    ///
    /// RP2350 datasheet f6dffdf503a8, section 2.1.6.1.
    fn reserve(&mut self, addr: u32) -> bool {
        let granted = self.exclusive_support(addr);
        self.reservation = granted.then_some(addr & !(GRANULE - 1));
        granted
    }

    /// An exclusive write succeeds if the core reserved its granule, as
    /// nothing else writes to RAM. Outside RAM it goes ahead but fails.
    ///
    /// Any exclusive write ends the reservation. The monitor ignores the
    /// core's ordinary writes, which do not end it. RP2350 datasheet
    /// f6dffdf503a8, sections 2.1.6.1 and 2.1.6.2.
    fn exclusive_write(&mut self, addr: u32) -> Exclusive {
        let reserved = self.reservation.take() == Some(addr & !(GRANULE - 1));
        match (self.exclusive_support(addr), reserved) {
            (true, true) => Exclusive::Succeeds,
            (true, false) => Exclusive::ShotDown,
            (false, _) => Exclusive::Unsupported,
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
    /// The core sleeps in WFI or h3.block, and nothing on a bare machine
    /// wakes it but the interrupt lines that whoever runs it sets, or
    /// [`Cpu::unblock`].
    Asleep,
}

/// A Hazard3 with flash and RAM.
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
    /// A machine whose core starts at the start of flash, with core 0's
    /// mtvec and hart ID, and the RP2350's 52 external interrupts.
    ///
    /// mtvec resets to 0x7ffc, a BASE of 0x1fff. RP2350 datasheet
    /// f6dffdf503a8, tables 387, 394 and 442.
    pub fn new() -> Self {
        let config = Config { reset_vector: FLASH_BASE, mtvec_reset: 0x7FFC, hart_id: 0, irqs: 52 };
        Machine { cpu: Cpu::new(config), mem: Memory::new(), allow_illegal: false }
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

    /// Execute one instruction or take an interrupt. Returns the cycles it
    /// took: 0 if the core is asleep.
    pub fn step(&mut self) -> Result<Cycles, ComponentFault> {
        let progress = self.cpu.step(&mut self.mem)?;
        if self.cpu.unblock_take() {
            self.cpu.unblock();
        }
        match progress {
            Progress::Done(cycles) => Ok(cycles),
            Progress::Asleep => Ok(0),
            Progress::Illegal { cycles, .. } if self.allow_illegal => Ok(cycles),
            Progress::Illegal { pc, opcode, .. } => {
                Err(ComponentFault::InvalidOpcode { pc, opcode })
            }
            Progress::Waiting(never) => match never {},
        }
    }

    /// Run until the program halts, the core falls asleep, or `max_steps`
    /// instructions and interrupts have run.
    pub fn run(&mut self, max_steps: u64) -> Result<Stop, ComponentFault> {
        for _ in 0..max_steps {
            let at = self.cpu.pc;
            self.step()?;
            if self.cpu.sleeping() {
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
