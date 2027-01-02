//! A bare machine: a core with flash and RAM and nothing else, laid out
//! like an STM32C031: 32 KiB of flash at 0x0800_0000, also visible at
//! address 0, and 12 KiB of RAM at 0x2000_0000.
//!
//! For running programs and comparing the core against other emulators.

use std::convert::Infallible;

use microsim_core::ComponentFault;
use microsim_loader::{LoadError, Segment};

#[cfg(feature = "armv7m")]
use crate::v7m;
#[cfg(feature = "armv8m")]
use crate::v8m;
use crate::wait_states::WaitStates;
use crate::{Answer, Bus, Cycles, Rights, Size};
#[cfg(feature = "armv6m")]
use crate::{Config, Cpu};

pub const FLASH_BASE: u32 = 0x0800_0000;
pub const FLASH_SIZE: u32 = 32 * 1024;
pub const RAM_BASE: u32 = 0x2000_0000;
pub const RAM_SIZE: u32 = 12 * 1024;

pub struct Memory {
    flash: Vec<u8>,
    ram: Vec<u8>,
    waits: Option<Box<dyn WaitStates>>,
    store_delays: bool,
}

impl Memory {
    fn new() -> Self {
        // Erased flash reads as all ones.
        Memory {
            flash: vec![0xFF; FLASH_SIZE as usize],
            ram: vec![0; RAM_SIZE as usize],
            waits: None,
            store_delays: false,
        }
    }

    /// Have the flash answer an ARMv7-M core as `waits` says.
    pub fn wait_states(&mut self, waits: impl WaitStates + 'static) {
        self.waits = Some(Box::new(waits));
    }

    /// Have a load from the RAM wait a cycle right after a store to it, on an
    /// ARMv7-M core: see [`Bus::store_delays_load`].
    pub fn store_delays(&mut self) {
        self.store_delays = true;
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
    /// Everything is memory on a bare machine.
    type Io = Infallible;

    fn fetch(
        &mut self,
        addr: u32,
        _: &dyn Fn() -> Rights,
    ) -> Result<Answer<u16, Infallible>, ComponentFault> {
        self.peek(addr, Size::Half)
            .map(|half| Answer::Now(half as u16))
            .ok_or(ComponentFault::BadProgramAddress { word_addr: addr })
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        _: &dyn Fn() -> Rights,
        _: Cycles,
    ) -> Result<Answer<u32, Infallible>, ComponentFault> {
        self.peek(addr, size).map(Answer::Now).ok_or(ComponentFault::BadDataAddress { addr })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        _: &dyn Fn() -> Rights,
        _: Cycles,
    ) -> Result<Answer<(), Infallible>, ComponentFault> {
        self.store(addr, size, value).map(Answer::Now)
    }

    fn wait_states(&mut self) -> Option<&mut dyn WaitStates> {
        match &mut self.waits {
            Some(waits) => Some(&mut **waits),
            None => None,
        }
    }

    fn has_wait_states(&self, addr: u32) -> bool {
        self.waits.is_some() && matches!(self.locate(addr, Size::Byte), Some((true, _)))
    }

    fn store_delays_load(&self, store: u32, load: u32) -> bool {
        self.store_delays
            && [store, load]
                .iter()
                .all(|&addr| matches!(self.locate(addr, Size::Byte), Some((false, _))))
    }
}

impl Memory {
    fn store(&mut self, addr: u32, size: Size, value: u32) -> Result<(), ComponentFault> {
        match self.locate(addr, size) {
            Some((false, offset)) => {
                for i in 0..size.bytes() as usize {
                    self.ram[offset + i] = (value >> (8 * i)) as u8;
                }
                Ok(())
            }
            // Writing flash takes the flash controller, which a bare
            // machine does not have.
            _ => Err(ComponentFault::BadDataAddress { addr }),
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

/// What a bare machine needs of its core.
pub trait BareCore {
    /// Cycles since power-on.
    fn now(&self) -> u64;
    /// The address of the next instruction.
    fn pc(&self) -> u32;
    fn reset(&mut self, mem: &mut Memory) -> Result<(), ComponentFault>;
    fn step(&mut self, mem: &mut Memory) -> Result<Cycles, ComponentFault>;
    fn sleeping(&self) -> bool;
    fn next_event(&self) -> Option<u64>;
    fn skip_until(&mut self, cycle: u64);
}

#[cfg(feature = "armv6m")]
impl BareCore for Cpu {
    fn now(&self) -> u64 {
        Cpu::now(self)
    }

    fn pc(&self) -> u32 {
        self.pc
    }

    fn reset(&mut self, mem: &mut Memory) -> Result<(), ComponentFault> {
        Cpu::reset(self, mem)
    }

    fn step(&mut self, mem: &mut Memory) -> Result<Cycles, ComponentFault> {
        Cpu::step(self, mem)
    }

    fn sleeping(&self) -> bool {
        Cpu::sleeping(self)
    }

    fn next_event(&self) -> Option<u64> {
        Cpu::next_event(self)
    }

    fn skip_until(&mut self, cycle: u64) {
        Cpu::skip_until(self, cycle);
    }
}

#[cfg(feature = "armv7m")]
impl BareCore for v7m::Cpu {
    fn now(&self) -> u64 {
        v7m::Cpu::now(self)
    }

    fn pc(&self) -> u32 {
        self.pc
    }

    fn reset(&mut self, mem: &mut Memory) -> Result<(), ComponentFault> {
        v7m::Cpu::reset(self, mem)
    }

    fn step(&mut self, mem: &mut Memory) -> Result<Cycles, ComponentFault> {
        v7m::Cpu::step(self, mem)
    }

    fn sleeping(&self) -> bool {
        v7m::Cpu::sleeping(self)
    }

    fn next_event(&self) -> Option<u64> {
        v7m::Cpu::next_event(self)
    }

    fn skip_until(&mut self, cycle: u64) {
        v7m::Cpu::skip_until(self, cycle);
    }
}

#[cfg(feature = "armv8m")]
impl BareCore for v8m::Cpu {
    fn now(&self) -> u64 {
        v8m::Cpu::now(self)
    }

    fn pc(&self) -> u32 {
        self.pc
    }

    fn reset(&mut self, mem: &mut Memory) -> Result<(), ComponentFault> {
        v8m::Cpu::reset(self, mem)
    }

    fn step(&mut self, mem: &mut Memory) -> Result<Cycles, ComponentFault> {
        v8m::Cpu::step(self, mem)
    }

    fn sleeping(&self) -> bool {
        v8m::Cpu::sleeping(self)
    }

    fn next_event(&self) -> Option<u64> {
        v8m::Cpu::next_event(self)
    }

    fn skip_until(&mut self, cycle: u64) {
        v8m::Cpu::skip_until(self, cycle);
    }
}

/// The core of a [`Machine`] that names none.
#[cfg(feature = "armv6m")]
type DefaultCpu = Cpu;
#[cfg(not(feature = "armv6m"))]
type DefaultCpu = Infallible;

pub struct Machine<C = DefaultCpu> {
    pub cpu: C,
    pub mem: Memory,
}

#[cfg(feature = "armv6m")]
impl Machine {
    /// A machine with the fast multiplier, as ST builds the core in the
    /// STM32C0 (DS13867 rev 4 section 3.1: "a single-cycle multiplier"),
    /// that stops on a HardFault: test programs have no vector table beyond
    /// the reset vector.
    pub fn new() -> Self {
        Self::with_config(Config { stop_on_hard_fault: true, ..Config::cortex_m0plus() })
    }

    pub fn with_config(config: Config) -> Self {
        Machine { cpu: Cpu::new(config), mem: Memory::new() }
    }
}

#[cfg(feature = "armv7m")]
impl Machine<v7m::Cpu> {
    /// A machine with a Cortex-M4 as ST builds it into the STM32F303, that
    /// stops on a HardFault: test programs have no vector table beyond the
    /// reset vector.
    pub fn cortex_m4() -> Self {
        Self::with_v7m_config(v7m::Config { stop_on_hard_fault: true, ..v7m::Config::cortex_m4f() })
    }

    pub fn with_v7m_config(config: v7m::Config) -> Self {
        Machine { cpu: v7m::Cpu::new(config), mem: Memory::new() }
    }
}

#[cfg(feature = "armv8m")]
impl Machine<v8m::Cpu> {
    /// A machine with a Cortex-M33 as ST builds it into the STM32U5, that
    /// stops on a HardFault: test programs have no vector table beyond the
    /// reset vector.
    pub fn cortex_m33() -> Self {
        Self::with_v8m_config(v8m::Config { stop_on_hard_fault: true, ..v8m::Config::cortex_m33() })
    }

    pub fn with_v8m_config(config: v8m::Config) -> Self {
        Machine { cpu: v8m::Cpu::new(config), mem: Memory::new() }
    }
}

impl<C: BareCore> Machine<C> {
    /// CPU cycles since reset.
    pub fn cycles(&self) -> u64 {
        self.cpu.now()
    }

    /// Put a firmware image into flash. Segments for RAM are refused: a
    /// program copies its initial data there itself. Unlike [`Mcu::load`],
    /// this does not reset the core, so tests can patch flash as they go:
    /// call [`Machine::reset`] for that.
    ///
    /// [`Mcu::load`]: crate::mcu::Mcu::load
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
    pub fn reset(&mut self) -> Result<(), ComponentFault> {
        self.cpu.reset(&mut self.mem)
    }

    /// Execute one instruction or take one exception. Returns the cycles
    /// that took: 0 if the core is asleep, or if the instruction takes none.
    pub fn step(&mut self) -> Result<u32, ComponentFault> {
        self.cpu.step(&mut self.mem)
    }

    /// Run until the program halts or `max_steps` instructions and
    /// exceptions have run. A sleeping core sleeps until SysTick wakes it.
    pub fn run(&mut self, max_steps: u64) -> Result<Stop, ComponentFault> {
        for _ in 0..max_steps {
            let at = self.cpu.pc();
            // An instruction may take no cycles too, such as one that
            // pipelines.
            if self.step()? == 0 && self.cpu.sleeping() {
                match self.cpu.next_event() {
                    Some(cycle) => self.cpu.skip_until(cycle),
                    None => return Ok(Stop::Asleep),
                }
                continue;
            }
            if self.cpu.pc() == at && !self.cpu.sleeping() {
                return Ok(Stop::Halted);
            }
        }
        Ok(Stop::Limit)
    }
}

#[cfg(feature = "armv6m")]
impl Default for Machine {
    fn default() -> Self {
        Self::new()
    }
}
