//! A Cortex-M microcontroller as a device in a [`Sim`](sim::Sim): the core, its
//! memories, and whatever peripherals the vendor put around it.
//!
//! Nothing here knows about any vendor. A chip crate describes its chip
//! with a [`Builder`]: the config of its core, and a [`Layout`] of memory
//! regions and aliases, peripherals at address ranges, and the pins they
//! drive. The layout is the same for each core. What a chip is built from
//! implements [`Describe`], which makes the builder once there is a simulation
//! to add the chip's nets to. Peripherals ask for interrupts with
//! bit n of [`Peripheral::interrupts`] for IRQ n of the NVIC.
//!
//! Running the chip in a simulation is [`microsim_core::chip`]'s part, the
//! same for every core.

use std::any::Any;
use std::collections::BTreeMap;
use std::convert::Infallible;
use std::ops::{Deref, DerefMut};

use microsim_core::chip::{
    self, BuildError, Core, IoAccess, Machine, Request, SecondCore, SharedState, Step, SupplyPin,
    Wiring,
};
pub use microsim_core::chip::{Chip, Io};
use microsim_core::peripheral::{
    AddressMap, Guard, MemoryRequest, Peripheral, PeripheralId, Peripherals,
};
use microsim_core::sim::net::NetId;
use microsim_core::sim::{self, Rate};
use microsim_core::{ComponentFault, Lines};
use microsim_loader::{LoadError, Segment};

use crate::deep_sleep::{self, DeepSleep};
use crate::fp_flags::{self, FpOutput};
use crate::step::Slowly;
use crate::{Answer, Bus, Config, Cpu, Cycles, Size, v7m, v8m};

/// A Cortex-M0+ microcontroller: a device in a [`Sim`](sim::Sim). One with
/// an ARMv7-M core is a [`v7m::Mcu`], and one with an ARMv8-M core a
/// [`v8m::Mcu`].
pub type Mcu = Machine<Cpu>;

/// A simulation with a single Cortex-M0+ chip in it.
pub type Standalone = chip::Standalone<Cpu>;

/// A block of memory: flash, RAM, or anything else that is plain bytes.
struct Region {
    name: &'static str,
    base: u32,
    data: Vec<u8>,
    writes: Writes,
    /// The banks that a peripheral which programs the region keeps the core
    /// from reading, a bit for each.
    closed: u32,
    /// The size of a bank, or more if the region has none.
    bank: usize,
    /// Bus masters reach the region, and not only the core.
    masters: bool,
    /// What a writable region is filled with at power-on.
    fill: u8,
}

impl Region {
    /// Whether an access of `size` at `offset` reaches a bank that is closed.
    fn is_closed(&self, offset: usize, size: Size) -> bool {
        let last = offset + size.bytes() as usize - 1;
        [offset, last].iter().any(|offset| self.closed & 1 << (offset / self.bank) != 0)
    }

    /// The little-endian value at `offset`.
    fn value(&self, offset: usize, size: Size) -> u32 {
        let bytes = &self.data[offset..offset + size.bytes() as usize];
        bytes.iter().rev().fold(0, |value, &byte| value << 8 | u32::from(byte))
    }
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
    /// Flash that a peripheral programs, which gets the write.
    Programmed,
}

/// The chip's memories.
#[derive(Default)]
pub struct Memory {
    regions: Vec<Region>,
    /// Another address range that shows a region: base, the region, and the
    /// offset in it that the range starts with.
    aliases: Vec<(u32, usize, usize)>,
    /// Whether an alias has come to show another region.
    remapped: bool,
    /// The guards of the regions that have one, by the region.
    guards: Vec<(usize, Guard)>,
    /// The regions that must not run code, and what a fetch faults with.
    codeless: Vec<(usize, &'static str)>,
    /// Where the core last fetched an instruction from. No chip with two cores
    /// has a [`Guard`], which this is for.
    code: u32,
}

impl Memory {
    /// Whether the guard of the memory at `addr` lets an access through that
    /// code at `code` makes, or a bus master, which runs none. It `writes`, or
    /// reads.
    fn check(
        &self,
        addr: u32,
        size: Size,
        code: Option<u32>,
        writes: bool,
    ) -> Result<(), ComponentFault> {
        if self.guards.is_empty() {
            return Ok(());
        }
        let Some((region, offset)) = self.locate(addr, size) else { return Ok(()) };
        let Some((_, guard)) = self.guards.iter().find(|&&(guarded, _)| guarded == region) else {
            return Ok(());
        };
        let code = code.and_then(|code| self.locate(code, Size::Half));
        let code = code.filter(|&(running, _)| running == region).map(|(_, offset)| offset);
        let base = self.regions[region].base;
        let private = guard.private.is_some_and(|(first, last)| {
            let area = (first - base) as usize..=(last - base) as usize;
            let reaches = offset <= *area.end() && offset + size.bytes() as usize > *area.start();
            reaches && !code.is_some_and(|code| area.contains(&code))
        });
        let read_only = writes
            && guard.read_only.iter().any(|&(first, last)| {
                offset <= (last - base) as usize
                    && offset + size.bytes() as usize > (first - base) as usize
            });
        if private || guard.own_code && code.is_none() || read_only {
            return Err(ComponentFault::Unmodelled { what: guard.what });
        }
        Ok(())
    }

    /// Whether the memory at `addr` runs code, if there is any.
    fn check_code(&self, addr: u32) -> Result<(), ComponentFault> {
        if self.codeless.is_empty() {
            return Ok(());
        }
        let region = self.locate(addr, Size::Half).map(|(region, _)| region);
        match self.codeless.iter().find(|&&(codeless, _)| Some(codeless) == region) {
            Some(&(_, what)) => Err(ComponentFault::Undefined { what }),
            None => Ok(()),
        }
    }

    /// Whether an access of a bus master at `addr` reaches memory, if there is
    /// any.
    fn masters_reach(&self, addr: u32, size: Size) -> bool {
        self.locate(addr, size).is_none_or(|(region, _)| self.regions[region].masters)
    }

    /// The region and offset an access of `size` at `addr` lands in.
    fn locate(&self, addr: u32, size: Size) -> Option<(usize, usize)> {
        let inside = |base: u32, region: &Region, from: usize| {
            let offset = addr.checked_sub(base)? as usize + from;
            (offset + size.bytes() as usize <= region.data.len()).then_some(offset)
        };
        let direct = self
            .regions
            .iter()
            .enumerate()
            .find_map(|(i, region)| Some((i, inside(region.base, region, 0)?)));
        direct.or_else(|| {
            let mut aliases = self.aliases.iter();
            aliases.find_map(|&(base, i, from)| Some((i, inside(base, &self.regions[i], from)?)))
        })
    }

    /// Read without side effects, for tests and debuggers.
    pub fn peek(&self, addr: u32, size: Size) -> Option<u32> {
        let (region, offset) = self.locate(addr, size)?;
        Some(self.regions[region].value(offset, size))
    }

    /// Read by the core or a bus master. `None` if no memory is there, or if
    /// it is closed: then the peripheral that programs it gets the access.
    fn fetch(&self, addr: u32, size: Size) -> Option<u32> {
        let (region, offset) = self.locate(addr, size)?;
        let region = &self.regions[region];
        if region.closed != 0 && region.is_closed(offset, size) {
            return None;
        }
        Some(region.value(offset, size))
    }

    /// Write by the core. `None` if no memory is there, or if a peripheral
    /// programs it.
    fn store(&mut self, addr: u32, size: Size, value: u32) -> Option<Result<(), ComponentFault>> {
        let (region, offset) = self.locate(addr, size)?;
        let region = &mut self.regions[region];
        match region.writes {
            Writes::Stored => {}
            Writes::Ignored => return Some(Ok(())),
            Writes::Programmed => return None,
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

    /// Put firmware into memory, flash included. Of a segment that does not
    /// fit, the start may be there.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        for segment in segments {
            let (mut addr, mut data) = (segment.addr, &segment.data[..]);
            // A segment may go on from one region into the next.
            while !data.is_empty() {
                let mut regions = self.regions.iter_mut();
                let target = regions.find_map(|region| {
                    let start = addr.checked_sub(region.base)? as usize;
                    region.data.get_mut(start..).filter(|target| !target.is_empty())
                });
                let Some(target) = target else {
                    let len = segment.data.len();
                    return Err(LoadError::OutOfRange { addr: segment.addr, len });
                };
                let (here, rest) = data.split_at(data.len().min(target.len()));
                target[..here.len()].copy_from_slice(here);
                (addr, data) = (addr.wrapping_add(here.len() as u32), rest);
            }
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

    /// Memory that the core writes as it likes is RAM, and loses what it holds.
    fn power_off(&mut self) {
        let ram = self.regions.iter_mut().filter(|region| region.writes == Writes::Stored);
        ram.for_each(|region| region.data.fill(region.fill));
    }

    /// A bus master reads as the core does, but finds nothing in a region
    /// that only the core reaches.
    fn master_read(&mut self, addr: u32, size: Size) -> Option<Result<u32, ComponentFault>> {
        if !self.masters_reach(addr, size) {
            return None;
        }
        if let Err(fault) = self.check(addr, size, None, false) {
            return Some(Err(fault));
        }
        self.fetch(addr, size).map(Ok)
    }

    /// A bus master writes as the core does, but finds nothing in a region
    /// that only the core reaches.
    fn master_write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
    ) -> Option<Result<(), ComponentFault>> {
        if !self.masters_reach(addr, size) {
            return None;
        }
        if let Err(fault) = self.check(addr, size, None, true) {
            return Some(Err(fault));
        }
        self.store(addr, size, value)
    }

    fn remapped_take(&mut self) -> bool {
        std::mem::take(&mut self.remapped)
    }

    /// Only a region that [`Layout::programs`] gave a peripheral takes
    /// requests, but that a writable one can lose its supply, any can have a
    /// guard or be forbidden to run code, and any can be shown where
    /// [`Layout::alias`] shows one.
    fn request(&mut self, request: MemoryRequest) -> Result<(), ComponentFault> {
        if let MemoryRequest::Guard { addr, guard } = request {
            let (index, _) =
                self.locate(addr, Size::Byte).ok_or(ComponentFault::BadDataAddress { addr })?;
            self.guards.retain(|&(guarded, _)| guarded != index);
            self.guards.extend(guard.map(|guard| (index, guard)));
            return Ok(());
        }
        if let MemoryRequest::ForbidCode { addr, what } = request {
            let (index, _) =
                self.locate(addr, Size::Byte).ok_or(ComponentFault::BadDataAddress { addr })?;
            self.codeless.retain(|&(codeless, _)| codeless != index);
            self.codeless.extend(what.map(|what| (index, what)));
            return Ok(());
        }
        if let MemoryRequest::PowerOff(addr) = request {
            let stored = |region: &Region| region.writes == Writes::Stored;
            let found = self.locate(addr, Size::Byte).map(|(region, _)| &mut self.regions[region]);
            let region = found.filter(|region| stored(region));
            let region = region.ok_or(ComponentFault::BadDataAddress { addr })?;
            region.data.fill(region.fill);
            return Ok(());
        }
        if let MemoryRequest::PowerOffPart { addr, len } = request {
            let found = self.locate(addr, Size::Byte);
            let found = found.map(|(region, offset)| (&mut self.regions[region], offset));
            let found = found.filter(|(region, _)| region.writes == Writes::Stored);
            let (region, offset) = found.ok_or(ComponentFault::BadDataAddress { addr })?;
            let part = region.data.get_mut(offset..offset + len as usize);
            part.ok_or(ComponentFault::BadDataAddress { addr })?.fill(region.fill);
            return Ok(());
        }
        if let MemoryRequest::Show { at, addr } = request {
            let found = self.locate(addr, Size::Byte);
            let to = found.ok_or(ComponentFault::BadDataAddress { addr })?;
            let alias = self.aliases.iter_mut().find(|&&mut (base, ..)| base == at);
            let (_, region, from) = alias.ok_or(ComponentFault::BadDataAddress { addr: at })?;
            self.remapped |= (*region, *from) != to;
            (*region, *from) = to;
            return Ok(());
        }
        let (MemoryRequest::Close(addr)
        | MemoryRequest::Open(addr)
        | MemoryRequest::Program { addr, .. }
        | MemoryRequest::Erase { addr, .. }
        | MemoryRequest::Guard { addr, .. }
        | MemoryRequest::ForbidCode { addr, .. }
        | MemoryRequest::Show { addr, .. }
        | MemoryRequest::PowerOffPart { addr, .. }
        | MemoryRequest::PowerOff(addr)) = request;
        let (index, offset) = self
            .locate(addr, Size::Byte)
            .filter(|&(region, _)| self.regions[region].writes == Writes::Programmed)
            .ok_or(ComponentFault::BadDataAddress { addr })?;
        let region = &mut self.regions[index];
        match request {
            MemoryRequest::Close(_) => region.closed |= 1 << (offset / region.bank),
            MemoryRequest::Open(_) => region.closed &= !(1 << (offset / region.bank)),
            MemoryRequest::Program { data, .. } => region
                .data
                .get_mut(offset..offset + data.len())
                .ok_or(ComponentFault::BadDataAddress { addr })?
                .copy_from_slice(&data),
            // Flash erases to all ones.
            MemoryRequest::Erase { len, .. } => region
                .data
                .get_mut(offset..offset + len as usize)
                .ok_or(ComponentFault::BadDataAddress { addr })?
                .fill(0xFF),
            MemoryRequest::PowerOff(_)
            | MemoryRequest::PowerOffPart { .. }
            | MemoryRequest::Show { .. }
            | MemoryRequest::Guard { .. }
            | MemoryRequest::ForbidCode { .. } => {
                unreachable!("they are served above")
            }
        }
        Ok(())
    }
}

/// An access that the instruction leaves to the chip.
#[derive(Clone, Copy)]
enum IoRequest {
    /// An access to a peripheral, and the clock edge it happens at.
    Access(u64, IoAccess),
    /// An access to memory, before which the chip's other core goes first, up
    /// to this cycle.
    Pause(u64, IoAccess),
}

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

impl InstructionBus<'_> {
    /// The pause before the access to memory in cycle `cycle` of the
    /// instruction, if the chip's other core has something to do before that.
    ///
    /// Only an instruction that makes several accesses pauses, from the second
    /// on. A single one is in its instruction's second cycle whichever core
    /// makes it, so that instructions in the order of their starts have their
    /// accesses in order too. The cycle of a pause is that of the start of an
    /// instruction that would make the access.
    fn pause(&self, cycle: Cycles, access: IoAccess) -> Option<IoRequest> {
        let turn = self.start + u64::from(cycle.saturating_sub(1));
        (cycle > 1 && turn > self.chip.alone_until()).then_some(IoRequest::Pause(turn, access))
    }

    /// Make the access before which the instruction has paused, now that its
    /// turn has come. A peripheral may have it all the same.
    fn paused_access(
        &mut self,
        access: IoAccess,
    ) -> Result<Answer<u32, IoRequest>, ComponentFault> {
        match access {
            IoAccess::Read(addr, size) => Ok(match self.mem.fetch(addr, size) {
                Some(value) => Answer::Now(value),
                None => match self.chip.peek(addr, size, self.start) {
                    Some(value) => Answer::Now(value),
                    None => Answer::Io(IoRequest::Access(self.start, access)),
                },
            }),
            IoAccess::Write(addr, size, value) => match self.mem.store(addr, size, value) {
                Some(result) => result.map(|()| Answer::Now(0)),
                None => Ok(Answer::Io(IoRequest::Access(self.start + 1, access))),
            },
            IoAccess::WriteBit(..) => unreachable!("an Arm core writes no single bits"),
        }
    }
}

impl Bus for InstructionBus<'_> {
    type Io = IoRequest;

    fn fetch(&mut self, addr: u32) -> Result<Answer<u16, IoRequest>, ComponentFault> {
        self.mem.check_code(addr)?;
        self.mem.code = addr;
        if let Some(half) = self.mem.fetch(addr, Size::Half) {
            return Ok(Answer::Now(half as u16));
        }
        if let Some(half) = self.chip.peek(addr, Size::Half, self.start) {
            return Ok(Answer::Now(half as u16));
        }
        // The fetch comes before the instruction's first cycle is over.
        Ok(Answer::Io(IoRequest::Access(self.start, IoAccess::Read(addr, Size::Half))))
    }

    fn read(
        &mut self,
        addr: u32,
        size: Size,
        cycle: Cycles,
    ) -> Result<Answer<u32, IoRequest>, ComponentFault> {
        self.mem.check(addr, size, Some(self.mem.code), false)?;
        let access = IoAccess::Read(addr, size);
        if let Some(pause) = self.pause(cycle, access) {
            return Ok(Answer::Io(pause));
        }
        if let Some(value) = self.mem.fetch(addr, size) {
            return Ok(Answer::Now(value));
        }
        let at = self.start + u64::from(cycle);
        if let Some(value) = self.chip.peek(addr, size, at) {
            return Ok(Answer::Now(value));
        }
        Ok(Answer::Io(IoRequest::Access(at, access)))
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
    ) -> Result<Answer<(), IoRequest>, ComponentFault> {
        self.mem.check(addr, size, Some(self.mem.code), true)?;
        let access = IoAccess::Write(addr, size, value);
        if let Some(pause) = self.pause(cycle, access) {
            return Ok(Answer::Io(pause));
        }
        if let Some(result) = self.mem.store(addr, size, value) {
            return result.map(Answer::Now);
        }
        // The write takes effect at the edge that ends its cycle.
        let edge = self.start + u64::from(cycle) + 1;
        Ok(Answer::Io(IoRequest::Access(edge, access)))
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

/// What a chip is built from, such as a vendor's description of it, or a
/// [`Builder`] itself, for a core whose config is `K`.
///
/// That is [`Config`] for the ARMv6-M core, [`v7m::Config`] for the ARMv7-M
/// one and [`v8m::Config`] for the ARMv8-M one.
///
/// [`Standalone::new`](chip::Standalone::new) and [`Mcu::builder`] take
/// anything that implements it.
pub trait Describe<K = Config>: Send + 'static {
    /// Describe the chip, adding the nets and drivers its peripherals need
    /// to its component, through `sim`, with its pins on the board's nets
    /// that `wiring` names.
    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder<K>, BuildError>;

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

impl<D: Describe<v7m::Config>> From<D> for Box<dyn Describe<v7m::Config>> {
    fn from(describe: D) -> Self {
        Box::new(describe)
    }
}

impl<D: Describe<v8m::Config>> From<D> for Box<dyn Describe<v8m::Config>> {
    fn from(describe: D) -> Self {
        Box::new(describe)
    }
}

/// What a chip has around its core, whichever core that is: its memories,
/// its peripherals and its pins. A vendor's peripheral models add
/// themselves to it.
pub struct Layout {
    name: String,
    rate: Rate,
    mem: Memory,
    peripherals: Peripherals,
    map: AddressMap,
    pins: BTreeMap<String, NetId>,
    shared: Box<dyn FnOnce(&mut Chip) -> SharedState + Send>,
    /// The core starts from reset as the chip is built.
    starts: bool,
    /// The second core, if the chip has one.
    second: Option<SecondCore>,
    /// The peripheral that hears FPSCR's flags: see [`fp_flags`].
    fp_flags: Option<PeripheralId>,
}

impl Layout {
    /// Have the peripherals share `state`, which a reset puts back as it is
    /// now. See [`BusCx::shared`].
    ///
    /// [`BusCx::shared`]: microsim_core::peripheral::BusCx::shared
    pub fn shared(&mut self, state: impl Any + Send + Clone) -> &mut Self {
        self.shared_with(|_| state)
    }

    /// Have the peripherals share what `state` returns, as with
    /// [`Layout::shared`]: for a state that names the clock domains that it
    /// adds to the chip.
    pub fn shared_with<T: Any + Send + Clone>(
        &mut self,
        state: impl FnOnce(&mut Chip) -> T + Send + 'static,
    ) -> &mut Self {
        self.shared = Box::new(|chip| SharedState::new(state(chip)));
        self
    }

    /// The rate of the chip's clock after reset.
    pub fn rate(&self) -> Rate {
        self.rate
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
        let data = vec![fill; size as usize];
        let region =
            Region { name, base, data, writes, closed: 0, bank: usize::MAX, masters: true, fill };
        self.mem.regions.push(region);
        self
    }

    /// Add RAM of `size` bytes that only the core reaches, filled with `fill`,
    /// such as the CCM SRAM of an STM32F3. A bus master finds nothing there.
    pub fn core_ram(&mut self, name: &'static str, base: u32, size: u32, fill: u8) -> &mut Self {
        let data = vec![fill; size as usize];
        let writes = Writes::Stored;
        let region =
            Region { name, base, data, writes, closed: 0, bank: usize::MAX, masters: false, fill };
        self.mem.regions.push(region);
        self
    }

    /// Add a read-only memory that holds `contents`. A write by the core
    /// has no effect and is no fault.
    pub fn rom(&mut self, name: &'static str, base: u32, contents: Vec<u8>) -> &mut Self {
        let writes = Writes::Ignored;
        self.mem.regions.push(Region {
            name,
            base,
            data: contents,
            writes,
            closed: 0,
            bank: usize::MAX,
            masters: true,
            fill: 0,
        });
        self
    }

    /// Show the region called `name` at `base` too, such as flash at
    /// address 0 for the vector table.
    pub fn alias(&mut self, base: u32, name: &str) -> &mut Self {
        let region = self.region(name);
        self.mem.aliases.push((base, region, 0));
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

    /// Have `peripheral` program the region called `name`, as a flash
    /// controller does, with [`BusCx::memory`].
    ///
    /// The peripheral gets the writes to the region's addresses, and to those
    /// of its aliases, and while it has the region closed the reads too. It
    /// can answer the core later, with [`BusCx::defer`]. An alias that is
    /// added after this is not covered.
    ///
    /// [`BusCx::memory`]: microsim_core::peripheral::BusCx::memory
    /// [`BusCx::defer`]: microsim_core::peripheral::BusCx::defer
    pub fn programs(&mut self, peripheral: PeripheralId, name: &str) -> &mut Self {
        self.programs_in_banks(peripheral, name, 1)
    }

    /// Have `peripheral` program the region called `name`, as with
    /// [`Self::programs`], where the region has `banks` banks of the same size.
    ///
    /// [`MemoryRequest::Close`] and [`MemoryRequest::Open`] close and open the
    /// bank at their address, and the others read on.
    pub fn programs_in_banks(
        &mut self,
        peripheral: PeripheralId,
        name: &str,
        banks: usize,
    ) -> &mut Self {
        let index = self.region(name);
        let region = &mut self.mem.regions[index];
        assert!((1..=32).contains(&banks) && region.data.len().is_multiple_of(banks));
        region.writes = Writes::Programmed;
        region.bank = region.data.len() / banks;
        let (base, size) = (region.base, region.data.len() as u32);
        let aliases = self.mem.aliases.iter().filter(|&&(_, shown, _)| shown == index);
        for first in std::iter::once(base).chain(aliases.map(|&(base, ..)| base)) {
            self.map.claim(first, first + (size - 1), peripheral);
        }
        self
    }

    /// The index of the region called `name`.
    fn region(&self, name: &str) -> usize {
        let found = self.mem.regions.iter().position(|region| region.name == name);
        found.expect("the region exists")
    }

    /// Add a peripheral with no addresses, such as the chip's reset logic,
    /// which the core never reaches.
    pub fn unmapped(&mut self, name: &str, peripheral: impl Peripheral) -> PeripheralId {
        self.peripherals.push(name, peripheral)
    }

    /// Have the lines of `peripheral` start at the chip's line `first`: see
    /// [`Peripherals::lines_place`].
    pub fn lines_place(&mut self, peripheral: PeripheralId, first: u32) -> &mut Self {
        self.peripherals.lines_place(peripheral, first);
        self
    }

    /// Have the sources of `peripheral` that request interrupt `line` start at
    /// bit `bit` of the line's: see [`Peripherals::sources_place`].
    pub fn sources_place(&mut self, peripheral: PeripheralId, line: u32, bit: u32) -> &mut Self {
        self.peripherals.sources_place(peripheral, line, bit);
        self
    }

    /// Give a peripheral the addresses `first..=last` too.
    pub fn claim(&mut self, peripheral: PeripheralId, first: u32, last: u32) -> &mut Self {
        self.map.claim(first, last, peripheral);
        self
    }

    /// Put what `wrap` makes of a peripheral in its place, such as one that
    /// refuses some of its accesses.
    pub fn wrap<P: Peripheral>(
        &mut self,
        peripheral: PeripheralId,
        wrap: impl FnOnce(Box<dyn Peripheral>) -> P,
    ) -> &mut Self {
        self.peripherals.wrap(peripheral, wrap);
        self
    }

    /// The peripheral called `name`, if it was added.
    pub fn find(&self, name: &str) -> Option<PeripheralId> {
        self.peripherals.find(name)
    }

    /// Have the core start from reset as the chip is built, for a chip
    /// whose memory holds its first code from the start, such as a boot
    /// ROM. Another chip starts once firmware is loaded with
    /// [`Mcu::load`].
    pub fn starts_as_built(&mut self) -> &mut Self {
        self.starts = true;
        self
    }

    /// Give the chip a second core like the first, as `second` has it, which
    /// reaches the same memory and peripherals. The chip does not build if its
    /// core is of ARMv7-M or ARMv8-M.
    pub fn second_core(&mut self, second: SecondCore) -> &mut Self {
        self.second = Some(second);
        self
    }

    /// Have `peripheral` hear FPSCR's flags whenever they change, as
    /// [`fp_flags`] says. The chip does not build if its core has no FPU.
    pub fn hears_fp_flags(&mut self, peripheral: PeripheralId) -> &mut Self {
        self.fp_flags = Some(peripheral);
        self
    }

    /// Name the pad that a net is on, such as `"PA5"`.
    pub fn pad(&mut self, name: impl Into<String>, net: NetId) -> &mut Self {
        self.pins.insert(name.into(), net);
        self
    }
}

/// Describes a chip, to add it to a simulation: its [`Layout`], and the
/// config of its core, `K`.
///
/// It dereferences to its layout, so that what adds memories and
/// peripherals does not depend on the core.
pub struct Builder<K = Config> {
    config: K,
    layout: Layout,
}

impl<K> Builder<K> {
    /// A chip called `name`, such as `"STM32C031C6T"`, with a core
    /// configured as `config`, clocked at `rate`.
    pub fn new(name: impl Into<String>, config: K, rate: impl Into<Rate>) -> Self {
        let layout = Layout {
            name: name.into(),
            rate: rate.into(),
            mem: Memory::default(),
            peripherals: Peripherals::new(),
            map: AddressMap::new(),
            pins: BTreeMap::new(),
            shared: Box::new(|_| SharedState::default()),
            starts: false,
            second: None,
            fp_flags: None,
        };
        Builder { config, layout }
    }
}

impl<K> Deref for Builder<K> {
    type Target = Layout;

    fn deref(&self) -> &Layout {
        &self.layout
    }
}

impl<K> DerefMut for Builder<K> {
    fn deref_mut(&mut self) -> &mut Layout {
        &mut self.layout
    }
}

impl<K: Send + 'static> Describe<K> for Builder<K> {
    fn describe(
        self: Box<Self>,
        _: &mut sim::Builder,
        _: Wiring,
    ) -> Result<Builder<K>, BuildError> {
        Ok(*self)
    }
}

/// What the chip around an Arm core needs of it, whichever architecture
/// it has. Each core's [`Core`] impl hands its work to the functions
/// below, which do it alike for each.
pub(crate) trait Cortex: Sized + Send + 'static {
    type Config: Clone;

    fn new(config: Self::Config) -> Self;
    /// Where a core configured as `config` has its vector table after reset.
    fn vector_table(_config: &Self::Config) -> u32 {
        0
    }
    fn now(&self) -> u64;
    /// The chip's interrupt request lines, line n for IRQ n.
    fn lines_set(&mut self, lines: &Lines);
    /// Whether the program asked for a system reset since this was last
    /// asked, as AIRCR.SYSRESETREQ does.
    fn reset_request_take(&mut self) -> bool;
    /// What tells an instruction that branches to itself from one that
    /// changes something: the PC, the SP, IPSR, and whether a lazy save of
    /// the floating-point state is to come, which keeps the others.
    fn place(&self) -> (u32, u32, u32, bool);
    fn sleeping(&self) -> bool;
    /// Where the core stands in deep sleep, if it sleeps that way.
    fn deep_sleep(&mut self) -> &mut Option<DeepSleep>;
    /// Have the peripheral `to` hear FPSCR's flags: false if the core has no
    /// FPU that outputs them.
    fn output_fp_flags(&mut self, _to: PeripheralId) -> bool {
        false
    }
    /// What the peripheral that hears FPSCR's flags was told, with the flags
    /// as they are, if one hears them.
    fn fp_output(&mut self) -> Option<(&mut FpOutput, u32)> {
        None
    }
    /// The turn and the access of the pause of the instruction in progress, for
    /// a core that can share its chip with another.
    fn paused(&mut self) -> Option<&mut Option<(u64, IoAccess)>> {
        None
    }
    /// Whether something wakes the core, with its lines as they were set.
    fn wakes(&mut self) -> bool;
    /// Stop SysTick's clocks at the current cycle.
    fn systick_stop(&mut self);
    /// Start SysTick's clocks again at the current cycle.
    fn systick_start(&mut self);
    fn begin(&mut self, bus: &mut impl Bus) -> Option<Cycles>;
    fn finish<B: Bus>(&mut self, bus: &mut B) -> Slowly<B::Io>
    where
        B::Io: Send + 'static;
    fn resume<B: Bus>(&mut self, bus: &mut B, answer: Result<u32, ComponentFault>) -> Slowly<B::Io>
    where
        B::Io: 'static;
}

impl Cortex for Cpu {
    type Config = Config;

    fn new(config: Config) -> Self {
        Cpu::new(config)
    }

    fn now(&self) -> u64 {
        Cpu::now(self)
    }

    fn lines_set(&mut self, lines: &Lines) {
        let (irqs, nmi) = nvic_lines(lines);
        self.irq_lines_set(irqs);
        self.nmi_line_set(nmi);
    }

    fn reset_request_take(&mut self) -> bool {
        std::mem::take(&mut self.reset_requested)
    }

    fn place(&self) -> (u32, u32, u32, bool) {
        (self.pc, self.sp(), self.ipsr, false)
    }

    fn sleeping(&self) -> bool {
        Cpu::sleeping(self)
    }

    fn deep_sleep(&mut self) -> &mut Option<DeepSleep> {
        &mut self.deep_sleep
    }

    fn paused(&mut self) -> Option<&mut Option<(u64, IoAccess)>> {
        Some(&mut self.paused)
    }

    fn wakes(&mut self) -> bool {
        Cpu::has_work(self)
    }

    fn systick_stop(&mut self) {
        self.scs.systick_stop(Cpu::now(self));
    }

    fn systick_start(&mut self) {
        self.scs.systick_start(Cpu::now(self));
    }

    fn begin(&mut self, bus: &mut impl Bus) -> Option<Cycles> {
        Cpu::begin(self, bus)
    }

    fn finish<B: Bus>(&mut self, bus: &mut B) -> Slowly<B::Io>
    where
        B::Io: Send + 'static,
    {
        Cpu::finish(self, bus)
    }

    fn resume<B: Bus>(&mut self, bus: &mut B, answer: Result<u32, ComponentFault>) -> Slowly<B::Io>
    where
        B::Io: 'static,
    {
        Cpu::resume(self, bus, answer)
    }
}

impl Cortex for v7m::Cpu {
    type Config = v7m::Config;

    fn new(config: v7m::Config) -> Self {
        v7m::Cpu::new(config)
    }

    fn now(&self) -> u64 {
        v7m::Cpu::now(self)
    }

    fn lines_set(&mut self, lines: &Lines) {
        self.irq_lines_set(lines.words());
    }

    fn reset_request_take(&mut self) -> bool {
        std::mem::take(&mut self.reset_requested)
    }

    fn place(&self) -> (u32, u32, u32, bool) {
        (self.pc, self.sp(), self.ipsr, self.scs.lspact())
    }

    fn sleeping(&self) -> bool {
        v7m::Cpu::sleeping(self)
    }

    fn deep_sleep(&mut self) -> &mut Option<DeepSleep> {
        &mut self.deep_sleep
    }

    fn output_fp_flags(&mut self, to: PeripheralId) -> bool {
        self.fp_output = self.config.fpu.then(|| FpOutput::new(to));
        self.config.fpu
    }

    fn fp_output(&mut self) -> Option<(&mut FpOutput, u32)> {
        Some((self.fp_output.as_mut()?, self.fpscr & fp_flags::FLAGS))
    }

    fn wakes(&mut self) -> bool {
        v7m::Cpu::has_work(self)
    }

    fn systick_stop(&mut self) {
        self.scs.systick_stop(v7m::Cpu::now(self));
    }

    fn systick_start(&mut self) {
        self.scs.systick_start(v7m::Cpu::now(self));
    }

    fn begin(&mut self, bus: &mut impl Bus) -> Option<Cycles> {
        v7m::Cpu::begin(self, bus)
    }

    fn finish<B: Bus>(&mut self, bus: &mut B) -> Slowly<B::Io>
    where
        B::Io: Send + 'static,
    {
        v7m::Cpu::finish(self, bus)
    }

    fn resume<B: Bus>(&mut self, bus: &mut B, answer: Result<u32, ComponentFault>) -> Slowly<B::Io>
    where
        B::Io: 'static,
    {
        v7m::Cpu::resume(self, bus, answer)
    }
}

impl Cortex for v8m::Cpu {
    type Config = v8m::Config;

    fn new(config: v8m::Config) -> Self {
        v8m::Cpu::new(config)
    }

    fn vector_table(config: &v8m::Config) -> u32 {
        config.init_vtor
    }

    fn now(&self) -> u64 {
        v8m::Cpu::now(self)
    }

    fn lines_set(&mut self, lines: &Lines) {
        self.irq_lines_set(lines.words());
    }

    fn reset_request_take(&mut self) -> bool {
        std::mem::take(&mut self.reset_requested)
    }

    fn place(&self) -> (u32, u32, u32, bool) {
        (self.pc, self.sp(), self.ipsr, self.scs.lspact())
    }

    fn sleeping(&self) -> bool {
        v8m::Cpu::sleeping(self)
    }

    fn deep_sleep(&mut self) -> &mut Option<DeepSleep> {
        &mut self.deep_sleep
    }

    fn output_fp_flags(&mut self, to: PeripheralId) -> bool {
        self.fp_output = self.config.fpu.then(|| FpOutput::new(to));
        self.config.fpu
    }

    fn fp_output(&mut self) -> Option<(&mut FpOutput, u32)> {
        Some((self.fp_output.as_mut()?, self.fpscr & fp_flags::FLAGS))
    }

    fn wakes(&mut self) -> bool {
        v8m::Cpu::has_work(self)
    }

    fn systick_stop(&mut self) {
        self.scs.systick_stop(v8m::Cpu::now(self));
    }

    fn systick_start(&mut self) {
        self.scs.systick_start(v8m::Cpu::now(self));
    }

    fn begin(&mut self, bus: &mut impl Bus) -> Option<Cycles> {
        v8m::Cpu::begin(self, bus)
    }

    fn finish<B: Bus>(&mut self, bus: &mut B) -> Slowly<B::Io>
    where
        B::Io: Send + 'static,
    {
        v8m::Cpu::finish(self, bus)
    }

    fn resume<B: Bus>(&mut self, bus: &mut B, answer: Result<u32, ComponentFault>) -> Slowly<B::Io>
    where
        B::Io: 'static,
    {
        v8m::Cpu::resume(self, bus, answer)
    }
}

/// Build the chip that `describe` describes, around a core of type `C`.
fn build<C: Cortex + Core<Memory = Memory>>(
    sim: &mut sim::Builder,
    describe: Box<dyn Describe<<C as Cortex>::Config>>,
    wiring: Wiring,
) -> Result<Machine<C>, BuildError> {
    let Builder { config, layout } = describe.describe(sim, wiring)?;
    let table = C::vector_table(&config);
    let readable = |addr: u32| layout.mem.peek(addr, Size::Word).is_some();
    if !readable(table) || !readable(table.wrapping_add(4)) {
        return Err(BuildError::Config {
            chip: layout.name,
            why: format!("a Cortex-M core needs memory at {table:#010x} for its vector table"),
        });
    }
    let io = Io::new(layout.peripherals, layout.map);
    let mut chip = Chip::new(io, layout.rate);
    let shared = (layout.shared)(&mut chip);
    let chip = chip.with_shared(shared);
    let second = layout.second.map(|second| (C::new(config.clone()), second));
    let mut core = C::new(config);
    if layout.second.is_some() && core.paused().is_none() {
        return Err(BuildError::Config {
            chip: layout.name,
            why: "a second core is only modelled for an ARMv6-M core".into(),
        });
    }
    if let Some(to) = layout.fp_flags
        && !core.output_fp_flags(to)
    {
        return Err(BuildError::Config {
            chip: layout.name,
            why: "a peripheral hears FPSCR's flags, but the core has no FPU that outputs them"
                .into(),
        });
    }
    let mut machine = Machine::new(layout.name, core, layout.mem, chip, layout.pins);
    if let Some((core, second)) = second {
        machine = machine.with_second_core(core, second);
    }
    if layout.starts {
        machine.core_reset();
    }
    Ok(machine)
}

/// Take an interrupt, or execute one instruction, as [`Core::advance`].
fn advance<C: Cortex>(
    core: &mut C,
    lines: &Lines,
    mem: &mut Memory,
    chip: &Chip,
) -> Result<Step, ComponentFault> {
    if core.reset_request_take() {
        let what = "a system reset request (AIRCR.SYSRESETREQ)";
        return Ok(Step::Waiting(core.now(), Request::Reset(what)));
    }
    core.lines_set(lines);
    if let Some(step) = fp_flags::advance(core) {
        return Ok(step);
    }
    if let Some(step) = deep_sleep::advance(core) {
        return Ok(step);
    }
    let (place, start) = (core.place(), core.now());
    let mut bus = InstructionBus { mem, chip, start };
    let cycles = match core.begin(&mut bus) {
        Some(cycles) => cycles,
        None => match core.finish(&mut bus) {
            Slowly::Done(result) => result?,
            Slowly::Waiting(request) => return Ok(waiting(core, request)),
        },
    };
    // An instruction may take no cycles too, such as one that pipelines.
    if cycles == 0 && core.sleeping() {
        return Ok(Step::Idle(1));
    }
    // An instruction that branches to itself changes nothing, so its
    // repetitions can be skipped, as long as the skipping stops where
    // an iteration would have ended anyway.
    if core.place() == place && !core.sleeping() {
        return Ok(Step::Idle(core.now() - start));
    }
    Ok(Step::Running)
}

/// Carry on with the instruction that waited, as [`Core::resume`].
///
/// An instruction that waited for a peripheral never branches to itself
/// unchanged, so it is never idle.
fn resume<C: Cortex>(
    core: &mut C,
    answer: Result<u32, ComponentFault>,
    mem: &mut Memory,
    chip: &Chip,
) -> Result<Step, ComponentFault> {
    if fp_flags::heard(core) {
        return answer.map(|_| Step::Running);
    }
    if let Some(step) = deep_sleep::heard(core) {
        return answer.map(|_| step);
    }
    let mut answer = answer;
    if let Some((cycle, access)) = core.paused().and_then(Option::take) {
        let mut bus = InstructionBus { mem: &mut *mem, chip, start: cycle + 1 };
        answer = match bus.paused_access(access) {
            Ok(Answer::Now(value)) => Ok(value),
            Ok(Answer::Io(request)) => return Ok(waiting(core, request)),
            Err(fault) => Err(fault),
        };
    }
    let mut bus = InstructionBus { mem, chip, start: core.now() };
    match core.resume(&mut bus, answer) {
        Slowly::Done(result) => result.map(|_| Step::Running),
        Slowly::Waiting(request) => Ok(waiting(core, request)),
    }
}

/// What the instruction in progress waits for.
fn waiting<C: Cortex>(core: &mut C, request: IoRequest) -> Step {
    match request {
        IoRequest::Access(cycle, access) => Step::Waiting(cycle, Request::Access(access)),
        IoRequest::Pause(cycle, access) => {
            let paused = core.paused().expect("only a core that shares its chip pauses");
            *paused = Some((cycle, access));
            Step::Paused(cycle)
        }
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
        build(sim, describe, wiring)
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
        lines: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        advance(self, lines, mem, chip)
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        resume(self, answer, mem, chip)
    }

    /// The RXEV input, which brings events from outside the core, as from
    /// another processor's SEV (DDI 0419E section B1.5.18).
    fn event_receive(&mut self) {
        Cpu::event_receive(self);
    }

    fn event_sent_take(&mut self) -> bool {
        std::mem::take(&mut self.event_sent)
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        Cortex::lines_set(self, lines);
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

impl Core for v7m::Cpu {
    type Memory = Memory;
    type Config = Box<dyn Describe<v7m::Config>>;

    fn supplies(describe: &Box<dyn Describe<v7m::Config>>) -> Vec<SupplyPin> {
        describe.supplies()
    }

    fn build(
        sim: &mut sim::Builder,
        describe: Box<dyn Describe<v7m::Config>>,
        wiring: Wiring,
    ) -> Result<Machine<v7m::Cpu>, BuildError> {
        build(sim, describe, wiring)
    }

    fn now(&self) -> u64 {
        v7m::Cpu::now(self)
    }

    /// Reset from the vector table.
    fn reset(&mut self, mem: &mut Memory) {
        // Reset only reads the vector table's two words from memory, which
        // the builder made sure exists.
        v7m::Cpu::reset(self, &mut MemoryBus(mem)).expect("the vector table is readable");
    }

    fn advance(
        &mut self,
        lines: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        advance(self, lines, mem, chip)
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        resume(self, answer, mem, chip)
    }

    /// The RXEV input, which brings events from outside the core, as from
    /// another processor's SEV (DDI 0403E.e section B1.5.18).
    fn event_receive(&mut self) {
        v7m::Cpu::event_receive(self);
    }

    fn has_work(&mut self, lines: &Lines) -> bool {
        Cortex::lines_set(self, lines);
        v7m::Cpu::has_work(self)
    }

    /// SysTick.
    fn next_event(&self) -> Option<u64> {
        v7m::Cpu::next_event(self)
    }

    fn skip_until(&mut self, cycle: u64) {
        v7m::Cpu::skip_until(self, cycle);
    }
}

impl Core for v8m::Cpu {
    type Memory = Memory;
    type Config = Box<dyn Describe<v8m::Config>>;

    fn supplies(describe: &Box<dyn Describe<v8m::Config>>) -> Vec<SupplyPin> {
        describe.supplies()
    }

    fn build(
        sim: &mut sim::Builder,
        describe: Box<dyn Describe<v8m::Config>>,
        wiring: Wiring,
    ) -> Result<Machine<v8m::Cpu>, BuildError> {
        build(sim, describe, wiring)
    }

    fn now(&self) -> u64 {
        v8m::Cpu::now(self)
    }

    /// Reset from the vector table.
    fn reset(&mut self, mem: &mut Memory) {
        // Reset only reads the vector table's two words from memory, which
        // the builder made sure exists.
        v8m::Cpu::reset(self, &mut MemoryBus(mem)).expect("the vector table is readable");
    }

    fn advance(
        &mut self,
        lines: &Lines,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        advance(self, lines, mem, chip)
    }

    fn resume(
        &mut self,
        answer: Result<u32, ComponentFault>,
        mem: &mut Memory,
        chip: &Chip,
    ) -> Result<Step, ComponentFault> {
        resume(self, answer, mem, chip)
    }

    /// The RXEV input, which brings events from outside the core, as from
    /// another processor's SEV (DDI 0553B.z, SEV and WFE).
    fn event_receive(&mut self) {
        v8m::Cpu::event_receive(self);
    }

    fn has_work(&mut self, _: &Lines) -> bool {
        v8m::Cpu::has_work(self)
    }

    fn next_event(&self) -> Option<u64> {
        v8m::Cpu::next_event(self)
    }

    fn skip_until(&mut self, cycle: u64) {
        v8m::Cpu::skip_until(self, cycle);
    }
}

/// The line with which a peripheral of an ARMv6-M chip requests the NMI, past
/// IRQ0 to IRQ31. That of an ARMv7-M or ARMv8-M chip is
/// [`nvic::NMI_LINE`](crate::nvic::NMI_LINE).
pub const NMI_LINE: u32 = 32;

/// The chip's interrupt request lines as the NVIC takes them, IRQ0 to IRQ31,
/// and whether the chip requests the NMI.
///
/// DDI 0419E section B3.4: "The ARMv6-M NVIC architecture supports up to 32
/// discrete interrupts, IRQ[31:0]". A chip whose peripherals request more
/// is built wrong.
fn nvic_lines(lines: &Lines) -> (u32, bool) {
    let nmi = 1 << NMI_LINE;
    let low = match lines.words() {
        &[low, 0, 0, 0] => u32::try_from(low & !nmi).ok().map(|irqs| (irqs, low & nmi != 0)),
        _ => None,
    };
    low.expect("an ARMv6-M NVIC has no IRQ past IRQ31")
}

#[cfg(test)]
mod tests {
    use super::*;

    /// DDI 0419E section B3.4: an ARMv6-M NVIC has IRQ0 to IRQ31. The next line
    /// is the NMI's.
    #[test]
    fn line_32_of_an_armv6m_chip_is_the_nmi() {
        assert_eq!(nvic_lines(&Lines::line(31)), (1 << 31, false));
        assert_eq!(nvic_lines(&(Lines::line(NMI_LINE) | Lines::line(0))), (1, true));
    }

    #[test]
    #[should_panic(expected = "no IRQ past IRQ31")]
    fn an_armv6m_chip_has_no_line_past_the_nmi() {
        nvic_lines(&Lines::line(33));
    }
}
