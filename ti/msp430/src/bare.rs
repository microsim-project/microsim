//! A bare machine: an MSP430 CPU or CPUX with RAM and flash and nothing
//! else.
//!
//! RAM from 0200h to 3FFFh, where the MSP430's RAM starts, SLAU144K section
//! 1.4.2, and flash from 4000h to 0FFFFh, where the vectors are and where
//! `msp430_asm!` puts programs. Erased flash reads as 0FFh. The machine of
//! CPUX, [`Machine::extended`], has RAM from 10000h to 0FFFFFh as well,
//! which programs can be loaded into, for running and addressing above the
//! lower 64 KB.
//!
//! For running programs and comparing the cores against other simulators.
//! Everything else in the address space faults.

use microsim_core::ComponentFault;
use microsim_loader::{LoadError, Segment};

use crate::cpux::{self, Cpux};
use crate::{Answer, Bus, Cpu, Step, Width};

pub const RAM_BASE: u32 = 0x0200;
pub const RAM_SIZE: u32 = 0x4000 - RAM_BASE;
pub const FLASH_BASE: u32 = 0x4000;
pub const FLASH_SIZE: u32 = 0x1_0000 - FLASH_BASE;
/// Where the RAM above the lower 64 KB of [`Machine::extended`] starts.
pub const UPPER_BASE: u32 = 0x1_0000;
pub const UPPER_SIZE: u32 = 0x10_0000 - UPPER_BASE;

/// A range of memory.
struct Region {
    base: u32,
    bytes: Vec<u8>,
    /// Whether the core can write it, which it cannot flash.
    writable: bool,
    /// Whether [`Machine::load`] puts programs there, which it does not
    /// put in the RAM of the lower 64 KB.
    loadable: bool,
}

/// The RAM and flash of a bare machine.
pub struct Memory {
    regions: Vec<Region>,
}

impl Memory {
    fn new() -> Self {
        Memory {
            regions: vec![
                Region {
                    base: RAM_BASE,
                    bytes: vec![0; RAM_SIZE as usize],
                    writable: true,
                    loadable: false,
                },
                // Erased flash reads as 1s. SLAU144K section 7.3.2.
                Region {
                    base: FLASH_BASE,
                    bytes: vec![0xFF; FLASH_SIZE as usize],
                    writable: false,
                    loadable: true,
                },
            ],
        }
    }

    /// The memory of [`Machine::extended`], with RAM above 64 KB.
    fn extended() -> Self {
        let mut memory = Memory::new();
        memory.regions.push(Region {
            base: UPPER_BASE,
            bytes: vec![0; UPPER_SIZE as usize],
            writable: true,
            loadable: true,
        });
        memory
    }

    /// The region `addr` is in, and the offset in it.
    fn locate(&self, addr: u32) -> Option<(usize, usize)> {
        self.regions.iter().enumerate().find_map(|(n, region)| {
            let offset = addr.checked_sub(region.base)? as usize;
            (offset < region.bytes.len()).then_some((n, offset))
        })
    }

    /// Read a byte without side effects, for tests.
    pub fn peek(&self, addr: u32) -> Option<u8> {
        let (region, offset) = self.locate(addr)?;
        Some(self.regions[region].bytes[offset])
    }

    /// Read a word without side effects, for tests.
    pub fn peek_word(&self, addr: u32) -> Option<u16> {
        Some(u16::from_le_bytes([self.peek(addr)?, self.peek(addr + 1)?]))
    }

    /// Write a byte of RAM or flash, for tests.
    pub fn poke(&mut self, addr: u32, value: u8) {
        let Some((region, offset)) = self.locate(addr) else {
            panic!("{addr:#06x} is neither flash nor RAM");
        };
        self.regions[region].bytes[offset] = value;
    }

    /// The whole of RAM from 0200h to 3FFFh.
    pub fn ram(&self) -> &[u8] {
        &self.regions[0].bytes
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
            match self.locate(at) {
                Some((region, offset)) if self.regions[region].writable => {
                    self.regions[region].bytes[offset] = byte;
                }
                Some(_) => return Err(ComponentFault::ReadOnly { addr: at }),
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

/// A core that a bare machine runs: [`Cpu`] or [`Cpux`].
pub trait Core {
    /// Reset the core.
    fn reset(&mut self);

    /// Start, take an interrupt or execute one instruction. A word that is
    /// no instruction faults with [`ComponentFault::InvalidOpcode`].
    fn step_on(&mut self, mem: &mut Memory) -> Result<Stepped, ComponentFault>;

    /// The PC.
    fn pc(&self) -> u32;

    /// Whether the CPU is off.
    fn sleeping(&self) -> bool;

    /// Whether an interrupt is to be taken.
    fn interrupted(&self) -> bool;

    /// MCLK's cycles since power-on.
    fn now(&self) -> u64;
}

impl Core for Cpu {
    fn reset(&mut self) {
        Cpu::reset(self);
    }

    fn step_on(&mut self, mem: &mut Memory) -> Result<Stepped, ComponentFault> {
        match self.step(mem)? {
            Step::Started(cycles) | Step::Ran(cycles) | Step::Entered { cycles, .. } => {
                Ok(Stepped::Cycles(cycles))
            }
            Step::Asleep => Ok(Stepped::Cycles(0)),
            Step::Disabled => Ok(Stepped::Disabled),
            Step::FetchReset { .. } => Ok(Stepped::FetchReset),
            Step::Illegal { pc, opcode } => {
                Err(ComponentFault::InvalidOpcode { pc: u32::from(pc), opcode })
            }
            Step::Waiting { .. } => unreachable!("a bare machine answers every access at once"),
        }
    }

    fn pc(&self) -> u32 {
        u32::from(self.registers().pc())
    }

    fn sleeping(&self) -> bool {
        Cpu::sleeping(self)
    }

    fn interrupted(&self) -> bool {
        self.next_interrupt().is_some()
    }

    fn now(&self) -> u64 {
        Cpu::now(self)
    }
}

impl Core for Cpux {
    fn reset(&mut self) {
        Cpux::reset(self);
    }

    fn step_on(&mut self, mem: &mut Memory) -> Result<Stepped, ComponentFault> {
        match self.step(mem)? {
            cpux::Step::Started(cycles)
            | cpux::Step::Ran(cycles)
            | cpux::Step::Entered { cycles, .. } => Ok(Stepped::Cycles(cycles)),
            cpux::Step::Asleep => Ok(Stepped::Cycles(0)),
            cpux::Step::FetchReset { .. } => Ok(Stepped::FetchReset),
            cpux::Step::Illegal { pc, opcode } => Err(ComponentFault::InvalidOpcode { pc, opcode }),
            cpux::Step::Waiting { .. } => {
                unreachable!("a bare machine answers every access at once")
            }
        }
    }

    fn pc(&self) -> u32 {
        self.registers().pc()
    }

    fn sleeping(&self) -> bool {
        Cpux::sleeping(self)
    }

    fn interrupted(&self) -> bool {
        self.next_interrupt().is_some()
    }

    fn now(&self) -> u64 {
        Cpux::now(self)
    }
}

/// A core with RAM and flash: the MSP430 CPU by default.
pub struct Machine<C = Cpu> {
    pub cpu: C,
    pub mem: Memory,
}

impl Machine {
    /// A machine of the MSP430 CPU, whose core is about to load the PC
    /// from the reset vector.
    pub fn new() -> Self {
        Machine { cpu: Cpu::new(), mem: Memory::new() }
    }
}

impl Machine<Cpux> {
    /// A machine of CPUX, with RAM above 64 KB, whose core is about to load
    /// the PC from the reset vector.
    pub fn extended() -> Self {
        Machine { cpu: Cpux::new(), mem: Memory::extended() }
    }
}

impl<C: Core> Machine<C> {
    /// MCLK's cycles since power-on.
    pub fn cycles(&self) -> u64 {
        self.cpu.now()
    }

    /// Put a firmware image into flash, or into the RAM above 64 KB.
    ///
    /// Other segments are refused: a program copies its initial data to RAM
    /// itself. This does not reset the core, so tests can patch flash as
    /// they go. [`Machine::reset`] does that.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        for segment in segments {
            let out = LoadError::OutOfRange { addr: segment.addr, len: segment.data.len() };
            let mut addr = segment.addr;
            let mut data = &segment.data[..];
            // A segment may run on into the next region, as the linker
            // joins the reset vector and `.upper` at 10000h into one.
            while !data.is_empty() {
                let region = self.mem.locate(addr).map(|(n, _)| &mut self.mem.regions[n]);
                let Some(region) = region.filter(|region| region.loadable) else {
                    return Err(out);
                };
                let start = (addr - region.base) as usize;
                let len = data.len().min(region.bytes.len() - start);
                region.bytes[start..start + len].copy_from_slice(&data[..len]);
                data = &data[len..];
                addr += len as u32;
            }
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
        self.cpu.step_on(&mut self.mem)
    }

    /// Run until the program halts, sleeps with nothing to wake it, or
    /// stops otherwise, or `max_steps` steps have run.
    pub fn run(&mut self, max_steps: u64) -> Result<Stop, ComponentFault> {
        for _ in 0..max_steps {
            if self.cpu.sleeping() && !self.cpu.interrupted() {
                return Ok(Stop::Asleep);
            }
            let at = self.cpu.pc();
            match self.step()? {
                Stepped::Disabled => return Ok(Stop::Disabled),
                Stepped::FetchReset => return Ok(Stop::FetchReset),
                Stepped::Cycles(_) => {}
            }
            if self.cpu.pc() == at && !self.cpu.sleeping() {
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
