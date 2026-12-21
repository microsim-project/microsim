//! A Cortex-M0+ microcontroller as a device in a [`Sim`](sim::Sim): the core, its
//! memories, and whatever peripherals the vendor put around it.
//!
//! Nothing here knows about any vendor. A chip crate describes its chip
//! with a [`Builder`]: memory regions and aliases, peripherals at address
//! ranges, and the pins they drive. What a chip is built from implements
//! [`Describe`], which makes the builder once there is a simulation to add
//! the chip's nets to. Peripherals ask for interrupts with
//! bit n of [`Peripheral::interrupts`] for IRQ n of the NVIC.
//!
//! Running the chip in a simulation is [`microsim_core::chip`]'s part, the
//! same for every core.

use std::any::Any;
use std::collections::BTreeMap;
use std::convert::Infallible;

use microsim_core::ComponentFault;
use microsim_core::chip::{
    self, BuildError, Core, IoAccess, Machine, Request, SharedState, Step, SupplyPin, Wiring,
};
use microsim_core::peripheral::{AddressMap, Peripheral, PeripheralId, Peripherals};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{self};
use microsim_loader::{LoadError, Segment};

use crate::step::Slowly;
use crate::{Answer, Bus, Config, Cpu, Cycles, Size};

pub use microsim_core::chip::{Chip, Io};

/// A Cortex-M0+ microcontroller: a device in a [`Sim`](sim::Sim).
pub type Mcu = Machine<Cpu>;

/// A simulation with a single Cortex-M0+ chip in it.
pub type Standalone = chip::Standalone<Cpu>;

/// A block of memory: flash, RAM, or anything else that is plain bytes.
struct Region {
    name: &'static str,
    base: u32,
    data: Vec<u8>,
    writes: Writes,
}

/// What a write by the core does to a region.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Writes {
    /// RAM.
    Stored,
    /// A ROM that takes writes without effect.
    Ignored,
    /// Flash, which is written by loading firmware. Programming it is not
    /// modelled.
    Unmodelled,
}

/// The chip's memories.
#[derive(Default)]
pub struct Memory {
    regions: Vec<Region>,
    /// Another address range that shows a region: base, and the region.
    aliases: Vec<(u32, usize)>,
}

impl Memory {
    /// The region and offset an access of `size` at `addr` lands in.
    fn locate(&self, addr: u32, size: Size) -> Option<(usize, usize)> {
        let inside = |base: u32, region: &Region| {
            let offset = addr.checked_sub(base)? as usize;
            (offset + size.bytes() as usize <= region.data.len()).then_some(offset)
        };
        let direct = self
            .regions
            .iter()
            .enumerate()
            .find_map(|(i, region)| Some((i, inside(region.base, region)?)));
        direct.or_else(|| {
            self.aliases.iter().find_map(|&(base, i)| Some((i, inside(base, &self.regions[i])?)))
        })
    }

    /// Read without side effects, for tests and debuggers.
    pub fn peek(&self, addr: u32, size: Size) -> Option<u32> {
        let (region, offset) = self.locate(addr, size)?;
        let bytes = &self.regions[region].data[offset..offset + size.bytes() as usize];
        Some(bytes.iter().rev().fold(0, |value, &byte| value << 8 | u32::from(byte)))
    }

    /// Write by the core. `None` if no memory is there.
    fn store(&mut self, addr: u32, size: Size, value: u32) -> Option<Result<(), ComponentFault>> {
        let (region, offset) = self.locate(addr, size)?;
        let region = &mut self.regions[region];
        match region.writes {
            Writes::Stored => {}
            Writes::Ignored => return Some(Ok(())),
            Writes::Unmodelled => {
                return Some(Err(ComponentFault::Unmodelled { what: "writing to flash" }));
            }
        }
        for (i, byte) in region.data[offset..offset + size.bytes() as usize].iter_mut().enumerate()
        {
            *byte = (value >> (8 * i)) as u8;
        }
        Some(Ok(()))
    }

    /// Put firmware into memory, flash included.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        for segment in segments {
            let len = segment.data.len();
            let region = self.regions.iter_mut().find(|region| {
                segment.addr >= region.base
                    && (segment.addr - region.base) as usize + len <= region.data.len()
            });
            let Some(region) = region else {
                return Err(LoadError::OutOfRange { addr: segment.addr, len });
            };
            let start = (segment.addr - region.base) as usize;
            region.data[start..start + len].copy_from_slice(&segment.data);
        }
        Ok(())
    }

    /// The contents of a region, by name.
    pub fn region(&self, name: &str) -> Option<&[u8]> {
        self.regions.iter().find(|region| region.name == name).map(|region| &region.data[..])
    }
}

impl chip::Memory for Memory {
    fn load(&mut self, segments: &[Segment], _: &mut Io) -> Result<(), LoadError> {
        Memory::load(self, segments)
    }

    fn debug_read(&self, addr: u32, size: Size) -> Option<u32> {
        self.peek(addr, size)
    }

    fn debug_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        self.store(addr, size, value)
    }

    /// A bus master reads as the core does.
    fn master_read(&mut self, addr: u32, size: Size) -> Option<Result<u32, ComponentFault>> {
        self.peek(addr, size).map(Ok)
    }

    /// A bus master writes as the core does.
    fn master_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        self.store(addr, size, value)
    }
}

/// A peripheral access, and the clock edge it happens at.
type IoRequest = (u64, IoAccess);

/// What an instruction reaches: the chip's memory at once, and its
/// peripherals through requests, which the chip performs while the
/// instruction waits. Code that is not in memory is fetched through
/// requests too.
///
/// A read that a peripheral can answer ahead of its cycle, with
/// [`Chip::peek`], is answered at once too. Code in the RP2040's external
/// flash runs from its cache that way, nearly 7 times as fast as when
/// every fetch is a request: 35 against 5.3 million cycles a second.
struct InstructionBus<'a> {
    mem: &'a mut Memory,
    chip: &'a Chip,
    /// The cycle the instruction started at.
    start: u64,
}

impl Bus for InstructionBus<'_> {
    type Io = IoRequest;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, IoRequest>, ComponentFault> {
        if let Some(half) = self.mem.peek(addr, Size::Half) {
            return Ok(Answer::Now(half as u16));
        }
        if let Some(half) = self.chip.peek(addr, Size::Half, self.start) {
            return Ok(Answer::Now(half as u16));
        }
        // The fetch comes before the instruction's first cycle is over.
        Ok(Answer::Io((self.start, IoAccess::Read(addr, Size::Half))))
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        cycle: Cycles,
    ) -> Result<Answer<u32, IoRequest>, ComponentFault> {
        if let Some(value) = self.mem.peek(addr, size) {
            return Ok(Answer::Now(value));
        }
        let at = self.start + u64::from(cycle);
        if let Some(value) = self.chip.peek(addr, size, at) {
            return Ok(Answer::Now(value));
        }
        Ok(Answer::Io((at, IoAccess::Read(addr, size))))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
    ) -> Result<Answer<(), IoRequest>, ComponentFault> {
        if let Some(result) = self.mem.store(addr, size, value) {
            return result.map(Answer::Now);
        }
        // The write takes effect at the edge that ends its cycle.
        let edge = self.start + u64::from(cycle) + 1;
        Ok(Answer::Io((edge, IoAccess::Write(addr, size, value))))
    }
}

/// Only memory, for reset, when nothing runs yet.
struct MemoryBus<'a>(&'a mut Memory);

impl Bus for MemoryBus<'_> {
    type Io = Infallible;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, Infallible>, ComponentFault> {
        self.0
            .peek(addr, Size::Half)
            .map(|half| Answer::Now(half as u16))
            .ok_or(ComponentFault::BadProgramAddress { word_addr: addr })
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        _: Cycles,
    ) -> Result<Answer<u32, Infallible>, ComponentFault> {
        self.0.peek(addr, size).map(Answer::Now).ok_or(ComponentFault::BadDataAddress { addr })
    }

    fn write(
        &mut self,
        addr: u32,
        _: Size,
        _: u32,
        _: Cycles,
    ) -> Result<Answer<(), Infallible>, ComponentFault> {
        Err(ComponentFault::BadDataAddress { addr })
    }
}

/// What a Cortex-M0+ chip is built from, such as a vendor's description
/// of it, or a [`Builder`] itself.
///
/// [`Standalone::new`](chip::Standalone::new) and [`Mcu::builder`] take
/// anything that implements it.
pub trait Describe: Send + 'static {
    /// Describe the chip, adding the nets and drivers its peripherals need
    /// to its component, through `sim`, with its pins on the board's nets
    /// that `wiring` names.
    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder, BuildError>;

    /// The supply pins of the chip's package, if its description has them.
    fn supplies(&self) -> Vec<SupplyPin> {
        Vec::new()
    }
}

impl<D: Describe> From<D> for Box<dyn Describe> {
    fn from(describe: D) -> Self {
        Box::new(describe)
    }
}

/// Describes a chip, to add it to a simulation.
pub struct Builder {
    name: String,
    config: Config,
    hz: u64,
    mem: Memory,
    peripherals: Peripherals,
    map: AddressMap,
    pins: BTreeMap<String, NetId>,
    shared: SharedState,
    /// The core starts from reset as the chip is built.
    starts: bool,
}

impl Builder {
    /// A chip called `name`, such as `"STM32C031C6T"`, with a core
    /// configured as `config`, clocked at `hz`.
    pub fn new(name: impl Into<String>, config: Config, hz: u64) -> Self {
        Builder {
            name: name.into(),
            config,
            hz,
            mem: Memory::default(),
            peripherals: Peripherals::new(),
            map: AddressMap::new(),
            pins: BTreeMap::new(),
            shared: SharedState::default(),
            starts: false,
        }
    }

    /// Have the peripherals share `state`, which a reset puts back as it is
    /// now. See [`BusCx::shared`].
    ///
    /// [`BusCx::shared`]: microsim_core::peripheral::BusCx::shared
    pub fn shared(&mut self, state: impl Any + Send + Clone) -> &mut Self {
        self.shared = SharedState::new(state);
        self
    }

    /// The frequency of the chip's clock after reset.
    pub fn hz(&self) -> u64 {
        self.hz
    }

    /// Add a memory region of `size` bytes, filled with `fill`. Only
    /// writable regions can be written by the core.
    pub fn memory(
        &mut self,
        name: &'static str,
        base: u32,
        size: u32,
        writable: bool,
        fill: u8,
    ) -> &mut Self {
        let writes = if writable { Writes::Stored } else { Writes::Unmodelled };
        self.mem.regions.push(Region { name, base, data: vec![fill; size as usize], writes });
        self
    }

    /// Add a read-only memory that holds `contents`. A write by the core
    /// has no effect and is no fault.
    pub fn rom(&mut self, name: &'static str, base: u32, contents: Vec<u8>) -> &mut Self {
        self.mem.regions.push(Region { name, base, data: contents, writes: Writes::Ignored });
        self
    }

    /// Show the region called `name` at `base` too, such as flash at
    /// address 0 for the vector table.
    pub fn alias(&mut self, base: u32, name: &str) -> &mut Self {
        let region = self
            .mem
            .regions
            .iter()
            .position(|region| region.name == name)
            .expect("the region exists");
        self.mem.aliases.push((base, region));
        self
    }

    /// Add a peripheral with the addresses `first..=last`.
    pub fn peripheral(
        &mut self,
        name: &str,
        first: u32,
        last: u32,
        peripheral: impl Peripheral,
    ) -> PeripheralId {
        let id = self.peripherals.push(name, peripheral);
        self.map.claim(first, last, id);
        id
    }

    /// Add a peripheral with no addresses, such as the chip's reset logic,
    /// which the core never reaches.
    pub fn unmapped(&mut self, name: &str, peripheral: impl Peripheral) -> PeripheralId {
        self.peripherals.push(name, peripheral)
    }

    /// Give a peripheral the addresses `first..=last` too.
    pub fn claim(&mut self, peripheral: PeripheralId, first: u32, last: u32) -> &mut Self {
        self.map.claim(first, last, peripheral);
        self
    }

    /// Have the core start from reset as the chip is built, for a chip
    /// whose memory holds its first code from the start, such as a boot
    /// ROM. Another chip starts once firmware is loaded with
    /// [`Mcu::load`].
    pub fn starts_as_built(&mut self) -> &mut Self {
        self.starts = true;
        self
    }

    /// Give a pin's net a name, such as `"PA5"`.
    pub fn pin(&mut self, name: impl Into<String>, net: NetId) -> &mut Self {
        self.pins.insert(name.into(), net);
        self
    }
}

impl Describe for Builder {
    fn describe(self: Box<Self>, _: &mut sim::Builder, _: Wiring) -> Result<Builder, BuildError> {
        Ok(*self)
    }
}

impl Core for Cpu {
    type Memory = Memory;
    type Config = Box<dyn Describe>;

    fn supplies(describe: &Box<dyn Describe>) -> Vec<SupplyPin> {
        describe.supplies()
    }

    fn build(
        sim: &mut sim::Builder,
        describe: Box<dyn Describe>,
        wiring: Wiring,
    ) -> Result<Mcu, BuildError> {
        let builder = describe.describe(sim, wiring)?;
        if builder.mem.peek(0, Size::Word).is_none() || builder.mem.peek(4, Size::Word).is_none() {
            return Err(BuildError::Config {
                chip: builder.name,
                why: "a Cortex-M0+ needs memory at address 0 for its vector table".into(),
            });
        }
        let io = Io::new(builder.peripherals, builder.map);
        let chip = Chip::new(io, builder.hz).with_shared(builder.shared);
        let cpu = Cpu::new(builder.config);
        let mut machine = Machine::new(builder.name, cpu, builder.mem, chip, builder.pins);
        if builder.starts {
            machine.reset_core();
        }
        Ok(machine)
    }

    fn now(&self) -> u64 {
        Cpu::now(self)
    }

    /// Reset from the vector table.
    fn reset(&mut self, mem: &mut Memory) {
        // Reset only reads the vector table's two words from memory, which
        // the builder made sure exists.
        Cpu::reset(self, &mut MemoryBus(mem)).expect("the vector table is readable");
    }

    fn advance(
        &mut self,
        lines: u64,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        if std::mem::take(&mut self.reset_requested) {
            let what = "a system reset request (AIRCR.SYSRESETREQ)";
            return Ok(Step::Waiting(Cpu::now(self), Request::Reset(what)));
        }
        self.set_irq_lines(nvic_lines(lines));
        let (pc, sp, ipsr, start) = (self.pc, self.sp(), self.ipsr, Cpu::now(self));
        let mut bus = InstructionBus { mem, chip, start };
        let cycles = match self.begin(&mut bus) {
            Some(cycles) => cycles,
            None => match self.finish(&mut bus) {
                Slowly::Done(result) => result?,
                Slowly::Waiting((cycle, access)) => {
                    return Ok(Step::Waiting(cycle, Request::Access(access)));
                }
            },
        };
        if cycles == 0 {
            return Ok(Step::Idle(1));
        }
        // An instruction that branches to itself changes nothing, so its
        // repetitions can be skipped, as long as the skipping stops where
        // an iteration would have ended anyway.
        if self.pc == pc && self.sp() == sp && self.ipsr == ipsr && !self.sleeping() {
            return Ok(Step::Idle(Cpu::now(self) - start));
        }
        Ok(Step::Running)
    }

    /// An instruction that waited for a peripheral never branches to
    /// itself unchanged, so it is never idle.
    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        let mut bus = InstructionBus { mem, chip, start: Cpu::now(self) };
        match Cpu::resume(self, &mut bus, answer) {
            Slowly::Done(result) => result.map(|_| Step::Running),
            Slowly::Waiting((cycle, access)) => Ok(Step::Waiting(cycle, Request::Access(access))),
        }
    }

    fn has_work(&mut self, lines: u64) -> bool {
        self.set_irq_lines(nvic_lines(lines));
        Cpu::has_work(self)
    }

    /// SysTick.
    fn next_event(&self) -> Option<u64> {
        Cpu::next_event(self)
    }

    fn skip_until(&mut self, cycle: u64) {
        Cpu::skip_until(self, cycle);
    }
}

/// The chip's interrupt request lines as the NVIC takes them, IRQ0 to IRQ31.
///
/// DDI 0419E section B3.4: "The ARMv6-M NVIC architecture supports up to 32
/// discrete interrupts, IRQ[31:0]". A chip whose peripherals request more
/// is built wrong.
fn nvic_lines(lines: u64) -> u32 {
    u32::try_from(lines).expect("an ARMv6-M NVIC has no IRQ past IRQ31")
}
