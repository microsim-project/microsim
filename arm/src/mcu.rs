//! A Cortex-M0+ microcontroller as a device in a [`Sim`]: the core, its
//! memories, and whatever peripherals the vendor put around it.
//!
//! Nothing here knows about any vendor. A chip crate describes its chip
//! with a [`Builder`]: memory regions and aliases, peripherals at address
//! ranges, and the pins they drive. Peripherals ask for interrupts with
//! bit n of [`Peripheral::interrupts`] for IRQ n of the NVIC.
//!
//! The chip owns its clock. Peripherals count its cycles; what they wait
//! for and what the core sleeps until become times for the simulation.

use std::collections::BTreeMap;
use std::ops::{Deref, DerefMut};

use microsim_core::Fault;
use microsim_core::peripheral::{AddressMap, BusCx, Peripheral, PeripheralId, Peripherals};
use microsim_core::sim::net::{Drive, DriverId, NetId, Nets};
use microsim_core::sim::{
    Activity, Clock, Device, DeviceCx, DeviceId, Effect, Id, Pollable, Sim, Stop, Time,
};
use microsim_loader::{LoadError, Segment};

use crate::{Bus, Config, Cpu, Cycles, Size};

/// A block of memory: flash, RAM, or anything else that is plain bytes.
struct Region {
    name: &'static str,
    base: u32,
    data: Vec<u8>,
    /// Whether the core can write it. Flash is written by loading firmware.
    writable: bool,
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
    fn store(&mut self, addr: u32, size: Size, value: u32) -> Option<Result<(), Fault>> {
        let (region, offset) = self.locate(addr, size)?;
        let region = &mut self.regions[region];
        if !region.writable {
            return Some(Err(Fault::Unmodelled { what: "writing to flash" }));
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

/// One access by the core to a peripheral.
#[derive(Clone, Copy)]
enum IoAccess {
    Read(u32, Size),
    Write(u32, Size, u32),
}

/// The peripherals, and what the chip keeps track of about them.
pub struct Io {
    pub peripherals: Peripherals,
    map: AddressMap,
    /// For each peripheral, the cycle it asked to be polled at.
    wakes: Vec<Option<u64>>,
    /// The cycle of the last poll, and the interrupt requests at that cycle
    /// and from the next one on.
    // TODO: check on hardware how many cycles pass between a peripheral
    // raising its flag and the NVIC seeing the request. The model makes
    // it one, as on the AVR.
    lines: (u64, u32, u32),
    /// Nets the simulation already tells the chip about.
    watched: Vec<NetId>,
}

impl Io {
    /// Poll every peripheral at `cx.cycle`. `watch` collects nets the
    /// simulation has to start telling the chip about.
    fn poll_all(&mut self, cx: &mut BusCx, watch: &mut Vec<NetId>) {
        for id in self.peripherals.ids() {
            self.peripherals.get_mut(id).poll(cx);
            let (wake, nets) = cx.take_requests();
            self.wakes[id.index()] = wake;
            for net in nets {
                if !self.watched.contains(&net) {
                    self.watched.push(net);
                    watch.push(net);
                }
            }
        }
        let lines = |cycle| {
            self.peripherals
                .ids()
                .fold(0, |lines, id| lines | self.peripherals.get(id).interrupts(cycle))
        };
        self.lines = (cx.cycle, lines(cx.cycle), lines(cx.cycle + 1));
    }

    /// The interrupt request lines at `cycle`, bit n for IRQ n.
    pub fn interrupts(&self, cycle: u64) -> u32 {
        let (polled, now, next) = self.lines;
        if cycle <= polled { now } else { next }
    }

    /// The next cycle at which a peripheral has something to do, or an
    /// interrupt request changes.
    fn wake(&self) -> Option<u64> {
        let (polled, now, next) = self.lines;
        let lines = (now != next).then_some(polled + 1);
        self.wakes.iter().copied().chain([lines]).flatten().min()
    }

    fn access(&mut self, access: IoAccess, cx: &mut BusCx) -> Result<u32, Fault> {
        let (IoAccess::Read(addr, _) | IoAccess::Write(addr, _, _)) = access;
        let Some(id) = self.map.find(addr) else {
            return Err(Fault::BadDataAddress { addr });
        };
        let peripheral = self.peripherals.get_mut(id);
        match access {
            IoAccess::Read(addr, size) => peripheral.read(addr, size, cx),
            IoAccess::Write(addr, size, value) => {
                peripheral.write(addr, size, value, cx).map(|()| 0)
            }
        }
    }
}

/// Everything on the chip except the core.
pub struct Chip {
    pub mem: Memory,
    pub io: Io,
    /// The core clock, which is also what the peripherals count.
    clock: Clock,
    /// Cycle at which the instruction being executed started.
    instruction_start: u64,
    /// The instruction being executed accessed a peripheral, so what the
    /// simulation has pending may have changed.
    touched_io: bool,
    /// Kept between uses to avoid allocating.
    effects: Vec<Effect>,
    watch: Vec<NetId>,
}

impl Chip {
    pub fn clock(&self) -> &Clock {
        &self.clock
    }

    /// Access a peripheral at `cycle`, then poll the peripherals and have
    /// the simulation make the changes they asked for.
    fn access(
        &mut self,
        sim: &mut Sim,
        me: DeviceId,
        cycle: u64,
        access: IoAccess,
    ) -> Result<u32, Fault> {
        let mut effects = std::mem::take(&mut self.effects);
        let mut watch = std::mem::take(&mut self.watch);
        let (result, frequency) = {
            let mut cx = BusCx::new(cycle, sim.nets(), &self.clock, &mut effects);
            let result = self.io.access(access, &mut cx);
            let frequency = cx.take_frequency();
            self.io.poll_all(&mut cx, &mut watch);
            assert!(cx.take_frequency().is_none(), "only a register write changes the clock");
            (result, frequency)
        };
        // Edge `cycle` keeps its time; the cycles after it are at the new
        // frequency. What the peripherals asked for is in cycles, so it
        // still holds, and becomes times below.
        if let Some(hz) = frequency {
            self.clock.set_frequency(cycle, hz);
        }
        for net in watch.drain(..) {
            sim.watch(net, me);
        }
        sim.apply(&mut effects);
        self.effects = effects;
        self.watch = watch;
        sim.set_wake(me, self.io.wake().map(|cycle| self.clock.time_of_edge(cycle)));
        result
    }
}

/// What the core sees of the chip while it executes: memory directly, and
/// every peripheral access in the simulation as it is at that cycle.
struct ChipBus<'a> {
    chip: &'a mut Chip,
    sim: &'a mut Sim,
    me: DeviceId,
}

impl ChipBus<'_> {
    /// Access a peripheral at `cycle`. Everything due by then happens
    /// first, and everything the access sets off at that instant happens
    /// before the instruction carries on.
    fn io(&mut self, cycle: u64, access: IoAccess) -> Result<u32, Fault> {
        let time = self.chip.clock.time_of_edge(cycle);
        self.sim.settle(time, Some((self.me, &mut *self.chip)))?;
        let result = self.chip.access(self.sim, self.me, cycle, access)?;
        // A pin the chip just changed may be one a peripheral watches.
        self.sim.settle(time, Some((self.me, &mut *self.chip)))?;
        self.chip.touched_io = true;
        Ok(result)
    }
}

impl Bus for ChipBus<'_> {
    fn fetch(&mut self, addr: u32) -> Result<u16, Fault> {
        self.chip
            .mem
            .peek(addr, Size::Half)
            .map(|half| half as u16)
            .ok_or(Fault::BadProgramAddress { word_addr: addr })
    }

    fn read(&mut self, addr: u32, size: Size, cycle: Cycles) -> Result<u32, Fault> {
        if let Some(value) = self.chip.mem.peek(addr, size) {
            return Ok(value);
        }
        let cycle = self.chip.instruction_start + u64::from(cycle);
        self.io(cycle, IoAccess::Read(addr, size))
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, cycle: Cycles) -> Result<(), Fault> {
        if let Some(result) = self.chip.mem.store(addr, size, value) {
            return result;
        }
        // The write takes effect at the edge that ends its cycle.
        let edge = self.chip.instruction_start + u64::from(cycle) + 1;
        self.io(edge, IoAccess::Write(addr, size, value)).map(|_| ())
    }
}

/// Only memory, for reset, when nothing runs yet.
struct MemoryBus<'a>(&'a mut Memory);

impl Bus for MemoryBus<'_> {
    fn fetch(&mut self, addr: u32) -> Result<u16, Fault> {
        self.0
            .peek(addr, Size::Half)
            .map(|half| half as u16)
            .ok_or(Fault::BadProgramAddress { word_addr: addr })
    }

    fn read(&mut self, addr: u32, size: Size, _: Cycles) -> Result<u32, Fault> {
        self.0.peek(addr, size).ok_or(Fault::BadDataAddress { addr })
    }

    fn write(&mut self, addr: u32, _: Size, _: u32, _: Cycles) -> Result<(), Fault> {
        Err(Fault::BadDataAddress { addr })
    }
}

/// Describes a chip, to add it to a simulation.
pub struct Builder {
    config: Config,
    hz: u64,
    mem: Memory,
    peripherals: Peripherals,
    map: AddressMap,
    pins: BTreeMap<String, NetId>,
}

impl Builder {
    /// A chip with a core configured as `config`, clocked at `hz`.
    pub fn new(config: Config, hz: u64) -> Self {
        Builder {
            config,
            hz,
            mem: Memory::default(),
            peripherals: Peripherals::new(),
            map: AddressMap::new(),
            pins: BTreeMap::new(),
        }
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
        self.mem.regions.push(Region { name, base, data: vec![fill; size as usize], writable });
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

    /// Give a pin's net a name, such as `"PA5"`.
    pub fn pin(&mut self, name: impl Into<String>, net: NetId) -> &mut Self {
        self.pins.insert(name.into(), net);
        self
    }

    /// Add the chip to a simulation. It starts from reset once firmware is
    /// loaded with [`Mcu::load`].
    ///
    /// Panics if there is no memory at address 0 for the vector table.
    pub fn add_to(self, sim: &mut Sim) -> Id<Mcu> {
        assert!(
            self.mem.peek(0, Size::Word).is_some() && self.mem.peek(4, Size::Word).is_some(),
            "a Cortex-M0+ chip needs memory at address 0 for its vector table"
        );
        let io = Io {
            wakes: vec![None; self.peripherals.len()],
            peripherals: self.peripherals,
            map: self.map,
            lines: (0, 0, 0),
            watched: Vec::new(),
        };
        let chip = Chip {
            mem: self.mem,
            io,
            clock: Clock::new(self.hz),
            instruction_start: 0,
            touched_io: false,
            effects: Vec::new(),
            watch: Vec::new(),
        };
        sim.add(Mcu { cpu: Cpu::new(self.config), chip, idle_period: 1, pins: self.pins })
    }
}

/// A Cortex-M0+ microcontroller: a device in a [`Sim`].
pub struct Mcu {
    pub cpu: Cpu,
    pub chip: Chip,
    /// While blocked: the core is in a loop of this many cycles that
    /// changes nothing, so it may only skip time in multiples of it. 1 when
    /// asleep.
    idle_period: u64,
    pins: BTreeMap<String, NetId>,
}

impl Mcu {
    /// Load a firmware image and reset the core, as at power-on.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        self.chip.mem.load(segments)?;
        self.reset();
        Ok(())
    }

    /// Reset the core from the vector table.
    pub fn reset(&mut self) {
        // Reset only reads the vector table's two words from memory, which
        // the builder made sure exists.
        self.cpu.reset(&mut MemoryBus(&mut self.chip.mem)).expect("the vector table is readable")
    }

    /// The net of a pin, by name.
    pub fn pin(&self, name: &str) -> Option<NetId> {
        self.pins.get(name).copied()
    }

    /// Core clock cycles since reset.
    pub fn cycles(&self) -> u64 {
        self.cpu.now()
    }

    /// The next cycle at which something wakes the chip: a peripheral, or
    /// the core's SysTick.
    fn wake_time(&self) -> Option<Time> {
        let cycle = [self.chip.io.wake(), self.cpu.next_event()].into_iter().flatten().min()?;
        Some(self.chip.clock.time_of_edge(cycle))
    }

    /// Do the next thing: take an exception, or execute one instruction.
    /// Everything due at the current cycle has happened.
    fn advance(&mut self, sim: &mut Sim, me: DeviceId) -> Result<Activity, Fault> {
        self.cpu.set_irq_lines(self.chip.io.interrupts(self.cpu.now()));
        let (pc, sp, ipsr, start) = (self.cpu.pc, self.cpu.sp(), self.cpu.ipsr, self.cpu.now());
        self.chip.instruction_start = start;
        let cycles = self.cpu.step(&mut ChipBus { chip: &mut self.chip, sim, me })?;
        if cycles == 0 {
            return Ok(self.blocked(sim, me, 1));
        }
        // An instruction that branches to itself changes nothing, so its
        // repetitions can be skipped, as long as the skipping stops where
        // an iteration would have ended anyway.
        if self.cpu.pc == pc && self.cpu.sp() == sp && self.cpu.ipsr == ipsr && !self.cpu.sleeping()
        {
            return Ok(self.blocked(sim, me, self.cpu.now() - start));
        }
        Ok(Activity::Running)
    }

    /// The core is asleep, or going round a loop of `period` cycles that
    /// changes nothing. It is blocked unless an interrupt ends that now.
    fn blocked(&mut self, sim: &mut Sim, me: DeviceId, period: u64) -> Activity {
        self.cpu.set_irq_lines(self.chip.io.interrupts(self.cpu.now()));
        if self.cpu.has_work() {
            return Activity::Running;
        }
        self.idle_period = period;
        sim.set_wake(me, self.wake_time());
        Activity::Blocked
    }
}

/// While the core executes, the simulation polls the chip without it.
impl Pollable for Chip {
    fn poll(&mut self, cx: &mut DeviceCx) {
        let cycle = self.clock.edge_at_or_after(cx.time);
        let mut watch = std::mem::take(&mut self.watch);
        let mut bus = BusCx::new(cycle, cx.nets, &self.clock, cx.effects);
        self.io.poll_all(&mut bus, &mut watch);
        assert!(bus.take_frequency().is_none(), "only a register write changes the clock");
        for net in watch.drain(..) {
            cx.watch(net);
        }
        self.watch = watch;
        if let Some(cycle) = self.io.wake() {
            cx.wake_at(self.clock.time_of_edge(cycle));
        }
    }
}

impl Pollable for Mcu {
    fn poll(&mut self, cx: &mut DeviceCx) {
        self.chip.poll(cx);
        // Polling a blocked core unblocks it, so what is due now needs no
        // wake: the core sees it when it runs.
        if let Some(time) = self.wake_time().filter(|&time| time > cx.time) {
            cx.wake_at(time);
        }
    }
}

impl Device for Mcu {
    fn local_time(&self) -> Option<Time> {
        Some(self.chip.clock.time_of_edge(self.cpu.now()))
    }

    fn step(&mut self, sim: &mut Sim, me: DeviceId) -> Result<Activity, Fault> {
        self.advance(sim, me)
    }

    fn execute(&mut self, sim: &mut Sim, me: DeviceId, limit: Time) -> Result<Activity, Fault> {
        // Until the core touches a peripheral, nothing outside it can
        // change, so neither can the limit, in cycles.
        let limit = self.chip.clock.edge_at_or_after(limit);
        self.chip.touched_io = false;
        loop {
            if self.advance(sim, me)? == Activity::Blocked {
                return Ok(Activity::Blocked);
            }
            if self.chip.touched_io || self.cpu.now() >= limit {
                return Ok(Activity::Running);
            }
        }
    }

    fn idle_until(&mut self, until: Time) {
        let now = self.cpu.now();
        let target = self.chip.clock.edge_at_or_after(until);
        if target > now {
            self.cpu.skip_until(now + (target - now).div_ceil(self.idle_period) * self.idle_period);
        }
    }
}

/// A simulation with a single chip in it and nothing connected to its pins
/// except what a test attaches. For anything more, build a [`Sim`].
///
/// The chip's fields and methods are available on this directly.
pub struct Standalone {
    pub sim: Sim,
    pub id: Id<Mcu>,
}

impl Standalone {
    /// Put a chip described by `builder` into a simulation of its own.
    pub fn new(builder: Builder) -> Self {
        Self::new_with(builder, |_, _| {})
    }

    /// Like [`Standalone::new`], for a chip whose peripherals need nets:
    /// `describe` adds them to the simulation and to the builder.
    pub fn new_with(mut builder: Builder, describe: impl FnOnce(&mut Sim, &mut Builder)) -> Self {
        let mut sim = Sim::new();
        describe(&mut sim, &mut builder);
        let id = builder.add_to(&mut sim);
        Standalone { sim, id }
    }

    pub fn nets(&self) -> &Nets {
        self.sim.nets()
    }

    pub fn nets_mut(&mut self) -> &mut Nets {
        self.sim.nets_mut()
    }

    /// The time the core has reached.
    pub fn now(&self) -> Time {
        self.time_of_cycle(self.cycles())
    }

    /// The time at which the given core cycle starts. For a cycle in the
    /// future this assumes that the clock frequency stays as it is.
    pub fn time_of_cycle(&self, cycle: u64) -> Time {
        self.chip.clock().time_of_edge(cycle)
    }

    /// Change a driver now.
    pub fn drive(&mut self, driver: DriverId, drive: Drive) {
        self.sim.drive(driver, drive);
    }

    /// Change a driver at a future time.
    pub fn schedule_drive(&mut self, driver: DriverId, drive: Drive, time: Time) {
        self.sim.schedule_drive(driver, drive, time);
    }

    /// Take one exception or execute one instruction. A core with nothing
    /// to do skips to the next event, if there is one.
    pub fn step(&mut self) -> Result<(), Fault> {
        self.sim.step(self.id.device())
    }

    /// Run until nothing more can happen or `max_cycles` more cycles have
    /// passed. The last instruction may run a few cycles past the limit.
    pub fn run(&mut self, max_cycles: u64) -> Result<Stop, Fault> {
        self.run_until(self.time_of_cycle(self.cycles().saturating_add(max_cycles)))
    }

    /// Run until nothing more can happen or the given time is reached.
    pub fn run_until(&mut self, deadline: Time) -> Result<Stop, Fault> {
        self.sim.run_until(deadline)
    }

    /// Run until the given time, even if the chip has nothing to do on the
    /// way: then it sleeps until that time.
    pub fn run_to(&mut self, deadline: Time) -> Result<Stop, Fault> {
        self.sim.run_to(deadline)
    }

    /// Read from the bus at the core's current cycle, as a debugger's
    /// access port does while the core runs.
    pub fn read(&mut self, addr: u32, size: Size) -> Result<u32, Fault> {
        self.debug_access(IoAccess::Read(addr, size))
    }

    /// Write to the bus at the core's current cycle, as a debugger's access
    /// port does while the core runs. A peripheral sees the write at that
    /// cycle's edge.
    pub fn write(&mut self, addr: u32, size: Size, value: u32) -> Result<(), Fault> {
        self.debug_access(IoAccess::Write(addr, size, value)).map(|_| ())
    }

    fn debug_access(&mut self, access: IoAccess) -> Result<u32, Fault> {
        let me = self.id.device();
        self.sim.with_device(self.id, |mcu, sim| {
            match access {
                IoAccess::Read(addr, size) => {
                    if let Some(value) = mcu.chip.mem.peek(addr, size) {
                        return Ok(value);
                    }
                }
                IoAccess::Write(addr, size, value) => {
                    if let Some(result) = mcu.chip.mem.store(addr, size, value) {
                        return result.map(|()| 0);
                    }
                }
            }
            let cycle = mcu.cpu.now();
            let time = mcu.chip.clock.time_of_edge(cycle);
            sim.settle(time, Some((me, &mut mcu.chip)))?;
            let result = mcu.chip.access(sim, me, cycle, access)?;
            sim.settle(time, Some((me, &mut mcu.chip)))?;
            // The core may have something to do now: polling it lets it
            // look.
            sim.set_wake(me, Some(time));
            Ok(result)
        })
    }
}

impl Deref for Standalone {
    type Target = Mcu;

    fn deref(&self) -> &Mcu {
        self.sim.get(self.id)
    }
}

impl DerefMut for Standalone {
    fn deref_mut(&mut self) -> &mut Mcu {
        self.sim.get_mut(self.id)
    }
}
