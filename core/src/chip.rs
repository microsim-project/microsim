//! A microcontroller as a device in a [`Sim`]: a CPU core, its memory, and
//! the peripherals around it, whatever the core.
//!
//! A CPU crate implements [`Core`] for its core and [`Memory`] for the
//! memory the core reaches directly. [`Machine`] does the rest, the same
//! for every chip:
//!
//! - It owns the chip's clock. Peripherals count its cycles. What they
//!   wait for, and what the core sleeps until, become times for the
//!   simulation.
//! - An access to a peripheral happens in the simulation as it is at that
//!   cycle: everything due by then happens first, and everything the access
//!   sets off at that instant happens before the instruction carries on.
//! - While the core executes, the simulation can still poll the
//!   peripherals, through the [`Chip`].
//! - A core that is asleep, or going round a loop that changes nothing,
//!   is blocked: time can skip ahead to whatever wakes it.

use std::any::Any;
use std::collections::BTreeMap;
use std::ops::{Deref, DerefMut};

use microsim_loader::{LoadError, Segment};

use crate::fault::Fault;
use crate::peripheral::{AddressMap, BusCx, Peripherals, Size};
use crate::sim::net::{Drive, DriverId, NetId, Nets};
use crate::sim::{
    Activity, Clock, Device, DeviceCx, DeviceId, Effect, Id, Pollable, Sim, Stop, Time,
};

/// One access by the core, or a debugger, to a peripheral's registers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IoAccess {
    Read(u32, Size),
    Write(u32, Size, u32),
    /// Set or clear one bit of a byte, for cores with instructions that do.
    WriteBit(u32, u8, bool),
}

impl IoAccess {
    pub fn addr(self) -> u32 {
        let (IoAccess::Read(addr, _) | IoAccess::Write(addr, ..) | IoAccess::WriteBit(addr, ..)) =
            self;
        addr
    }
}

/// The peripherals, and what the chip keeps track of about them.
pub struct Io {
    pub peripherals: Peripherals,
    map: AddressMap,
    /// The earliest cycle a peripheral asked to be polled at, when they
    /// were last polled.
    wake: Option<u64>,
    /// The cycle of the last poll, and the interrupt requests at that cycle
    /// and from the next one on. A flag raised at one edge requests its
    /// interrupt from the next.
    // TODO: check on Cortex-M0+ hardware how many cycles pass between a
    // peripheral raising its flag and the NVIC seeing the request. The
    // model makes it one, as on the AVR.
    lines: (u64, u32, u32),
    /// Nets the simulation already tells the chip about.
    watched: Vec<NetId>,
}

impl Io {
    /// Peripherals at the addresses `map` gives them.
    pub fn new(peripherals: Peripherals, map: AddressMap) -> Io {
        Io { wake: None, peripherals, map, lines: (0, 0, 0), watched: Vec::new() }
    }

    /// Poll every peripheral at `cx.cycle`. Polling one that has nothing to
    /// do is harmless, and simpler than working out which ones do. `watch`
    /// collects nets the simulation has to start telling the chip about.
    fn poll_all(&mut self, cx: &mut BusCx, watch: &mut Vec<NetId>) {
        let mut earliest: Option<u64> = None;
        for id in self.peripherals.ids() {
            self.peripherals.get_mut(id).poll(cx);
            let (wake, nets) = cx.take_requests();
            if let Some(wake) = wake {
                earliest = Some(earliest.map_or(wake, |earliest| earliest.min(wake)));
            }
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
        self.wake = earliest;
    }

    /// The interrupt requests visible at `cycle`, one bit per line.
    pub fn interrupts(&self, cycle: u64) -> u32 {
        let (polled, now, next) = self.lines;
        if cycle <= polled { now } else { next }
    }

    /// The next cycle at which a peripheral has something to do, or an
    /// interrupt request changes.
    fn wake(&self) -> Option<u64> {
        let (polled, now, next) = self.lines;
        match (self.wake, (now != next).then_some(polled + 1)) {
            (Some(wake), Some(lines)) => Some(wake.min(lines)),
            (wake, lines) => wake.or(lines),
        }
    }

    /// `None` if no peripheral has the address.
    fn access(&mut self, access: IoAccess, cx: &mut BusCx) -> Result<Option<u32>, Fault> {
        let Some(id) = self.map.find(access.addr()) else { return Ok(None) };
        let peripheral = self.peripherals.get_mut(id);
        match access {
            IoAccess::Read(addr, size) => peripheral.read(addr, size, cx).map(Some),
            IoAccess::Write(addr, size, value) => {
                peripheral.write(addr, size, value, cx).map(|()| Some(0))
            }
            IoAccess::WriteBit(addr, bit, value) => {
                peripheral.write_bit(addr, bit, value, cx).map(|()| Some(0))
            }
        }
    }
}

/// Everything on the chip except the core and its memory.
pub struct Chip {
    pub io: Io,
    /// The core clock, which is also what the peripherals count.
    clock: Clock,
    /// Cycle at which the instruction being executed started.
    instruction_start: u64,
    /// The instruction being executed accessed a peripheral, so what the
    /// simulation has pending may have changed.
    touched_io: bool,
    /// What the peripherals share. See [`BusCx::shared`].
    shared: Box<dyn Any + Send>,
    /// Cycles for which the instruction being executed asked to halt the
    /// core after it. See [`BusCx::halt_core`].
    halt: u64,
    /// Kept between uses to avoid allocating.
    effects: Vec<Effect>,
    watch: Vec<NetId>,
}

impl Chip {
    /// Peripherals, counting a clock that starts at `hz`, and sharing
    /// nothing.
    pub fn new(io: Io, hz: u64) -> Chip {
        Chip {
            io,
            clock: Clock::new(hz),
            instruction_start: 0,
            touched_io: false,
            shared: Box::new(()),
            halt: 0,
            effects: Vec::new(),
            watch: Vec::new(),
        }
    }

    /// Have the peripherals share `state`, reached through
    /// [`BusCx::shared`].
    pub fn with_shared(mut self, state: Box<dyn Any + Send>) -> Chip {
        self.shared = state;
        self
    }

    /// What the peripherals share, to look at from outside. Panics if it
    /// is not a `T`.
    pub fn shared<T: Any>(&self) -> &T {
        self.shared.downcast_ref().expect("the chip's peripherals share a value of this type")
    }

    pub fn clock(&self) -> &Clock {
        &self.clock
    }

    /// Do something to the peripherals at `cycle`, then poll them. What
    /// they ask for goes into `cx`, as when the chip is polled.
    fn perform<R>(
        &mut self,
        cx: &mut DeviceCx,
        cycle: u64,
        act: impl FnOnce(&mut Io, &mut BusCx) -> R,
    ) -> R {
        let mut watch = std::mem::take(&mut self.watch);
        let (result, frequency) = {
            let mut bus =
                BusCx::new(cycle, cx.nets, &self.clock, cx.effects).with_shared(&mut *self.shared);
            let result = act(&mut self.io, &mut bus);
            let frequency = bus.take_frequency();
            self.halt += bus.take_halt();
            self.io.poll_all(&mut bus, &mut watch);
            assert!(bus.take_frequency().is_none(), "only a register write changes the clock");
            assert_eq!(bus.take_halt(), 0, "only a register access halts the core");
            (result, frequency)
        };
        // What the peripherals asked for is in cycles, so it still holds,
        // and becomes times below.
        if let Some((from_edge, hz)) = frequency {
            self.clock.set_frequency(from_edge, hz);
        }
        for net in watch.drain(..) {
            cx.watch(net);
        }
        self.watch = watch;
        if let Some(cycle) = self.io.wake() {
            cx.wake_at(self.clock.time_of_edge(cycle));
        }
        result
    }

    /// Like [`Chip::perform`], for a core that performs its accesses
    /// itself, in the middle of executing: the simulation makes the changes
    /// at once.
    fn run<R>(
        &mut self,
        sim: &mut Sim,
        me: DeviceId,
        cycle: u64,
        act: impl FnOnce(&mut Io, &mut BusCx) -> R,
    ) -> R {
        let mut effects = std::mem::take(&mut self.effects);
        let mut watch = Vec::new();
        let time = self.clock.time_of_edge(cycle);
        let (result, wake) = {
            let mut cx = DeviceCx::new(time, sim.nets(), &mut effects, &mut watch);
            let result = self.perform(&mut cx, cycle, act);
            (result, cx.wake())
        };
        for net in watch {
            sim.watch(net, me);
        }
        sim.apply(&mut effects);
        self.effects = effects;
        sim.set_wake(me, wake);
        result
    }

    fn access(
        &mut self,
        sim: &mut Sim,
        me: DeviceId,
        cycle: u64,
        access: IoAccess,
    ) -> Result<Option<u32>, Fault> {
        self.run(sim, me, cycle, |io, cx| io.access(access, cx))
    }
}

/// While the core executes, the simulation polls the chip without it.
impl Pollable for Chip {
    fn poll(&mut self, cx: &mut DeviceCx) {
        let cycle = self.clock.edge_at_or_after(cx.time);
        let mut watch = std::mem::take(&mut self.watch);
        let mut bus =
            BusCx::new(cycle, cx.nets, &self.clock, cx.effects).with_shared(&mut *self.shared);
        self.io.poll_all(&mut bus, &mut watch);
        assert!(bus.take_frequency().is_none(), "only a register write changes the clock");
        assert_eq!(bus.take_halt(), 0, "only a register access halts the core");
        for net in watch.drain(..) {
            cx.watch(net);
        }
        self.watch = watch;
        if let Some(cycle) = self.io.wake() {
            cx.wake_at(self.clock.time_of_edge(cycle));
        }
    }
}

/// What a core sees of the chip while it executes: its memory directly, and
/// every peripheral access in the simulation as it is at that cycle.
pub struct CoreBus<'a, M> {
    pub mem: &'a mut M,
    pub chip: &'a mut Chip,
    sim: &'a mut Sim,
    me: DeviceId,
}

impl<M: Memory> CoreBus<'_, M> {
    /// The instruction or exception entry about to run starts at `cycle`.
    pub fn start_instruction(&mut self, cycle: u64) {
        self.chip.instruction_start = cycle;
    }

    /// The cycle the current instruction started at.
    pub fn instruction_start(&self) -> u64 {
        self.chip.instruction_start
    }

    /// Access a peripheral at `cycle`. Everything due by then happens
    /// first, and everything the access sets off at that instant happens
    /// before the instruction carries on. An address no peripheral has is
    /// up to [`Memory::unclaimed`].
    pub fn io(&mut self, cycle: u64, access: IoAccess) -> Result<u32, Fault> {
        let time = self.chip.clock.time_of_edge(cycle);
        self.sim.settle(time, Some((self.me, &mut *self.chip)))?;
        let result = self.chip.access(self.sim, self.me, cycle, access)?;
        // A pin the chip just changed may be one a peripheral watches.
        self.sim.settle(time, Some((self.me, &mut *self.chip)))?;
        self.chip.touched_io = true;
        match result {
            Some(value) => Ok(value),
            None => self.mem.unclaimed(access),
        }
    }

    /// The cycles for which the accesses of the instruction just executed
    /// asked to halt the core before the next. See [`BusCx::halt_core`].
    pub fn take_halt(&mut self) -> u64 {
        std::mem::take(&mut self.chip.halt)
    }

    /// The core has entered the handler for `vector` at `cycle`: tell the
    /// peripherals, for those that clear their flag then.
    pub fn acknowledge(&mut self, cycle: u64, vector: u32) {
        self.chip.run(self.sim, self.me, cycle, |io, cx| {
            for id in io.peripherals.ids() {
                io.peripherals.get_mut(id).acknowledge(vector, cx);
            }
        });
        self.chip.touched_io = true;
    }
}

/// What the next step of a core did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Running,
    /// The instruction waits for an access to a peripheral at this cycle.
    /// [`Core::resume`] carries on with its answer.
    Waiting(u64, IoAccess),
    /// The core is asleep, or going round a loop of this many cycles that
    /// changes nothing. It may only skip time in multiples of it: 1 when
    /// asleep.
    Idle(u64),
}

/// A CPU core, as a [`Machine`] needs it.
pub trait Core: Sized + Send + 'static {
    /// The memory the core reaches without going through the peripherals.
    type Memory: Memory;
    /// What it takes to build the chip.
    type Config;

    /// Build the chip, adding its nets to `sim`.
    fn build(sim: &mut Sim, config: Self::Config) -> Machine<Self>;

    /// Cycles since power-on. Reset must keep counting: the simulation
    /// around the chip cannot go back in time.
    fn now(&self) -> u64;

    /// Reset the core, as at power-on, with `mem` as it is.
    fn reset(&mut self, mem: &mut Self::Memory);

    /// Do the next thing: take an interrupt, or execute one instruction.
    /// `lines` are the interrupt requests at the current cycle.
    fn advance(&mut self, lines: u32, bus: &mut CoreBus<'_, Self::Memory>) -> Result<Step, Fault>;

    /// Carry on with the instruction that [`Core::advance`], or this,
    /// left waiting for an access, with what the access came to.
    fn resume(
        &mut self,
        _answer: Result<u32, Fault>,
        _mem: &mut Self::Memory,
    ) -> Result<Step, Fault> {
        unreachable!("this core performs its accesses itself")
    }

    /// Whether an idle core has something to do with these interrupt
    /// requests.
    fn has_work(&mut self, lines: u32) -> bool;

    /// The next cycle at which the core itself has something to do, such
    /// as a timer of its own, while it is idle.
    fn next_event(&self) -> Option<u64> {
        None
    }

    /// Let time pass while idle, to `cycle`.
    fn skip_until(&mut self, cycle: u64);
}

/// The memory a core reaches directly.
pub trait Memory: Send + 'static {
    /// Put firmware into memory, and into a peripheral that keeps memory
    /// of its own, such as an EEPROM.
    fn load(&mut self, segments: &[Segment], io: &mut Io) -> Result<(), LoadError>;

    /// Read without side effects, for a debugger. `None` if no memory is
    /// there: then the access goes to the peripherals.
    fn debug_read(&self, addr: u32, size: Size) -> Option<u32>;

    /// Write, for a debugger. `None` if no memory is there.
    fn debug_write(&mut self, addr: u32, size: Size, value: u32) -> Option<Result<(), Fault>>;

    /// An access to an address that neither memory nor a peripheral has.
    fn unclaimed(&mut self, access: IoAccess) -> Result<u32, Fault> {
        Err(Fault::BadDataAddress { addr: access.addr() })
    }
}

/// A microcontroller: a device in a [`Sim`].
pub struct Machine<C: Core> {
    pub cpu: C,
    pub mem: C::Memory,
    pub chip: Chip,
    /// While blocked: the core is in a loop of this many cycles that
    /// changes nothing, so it may only skip time in multiples of it.
    idle_period: u64,
    /// The access the instruction being executed waits for, and its cycle.
    waiting: Option<(u64, IoAccess)>,
    pins: BTreeMap<String, NetId>,
}

impl<C: Core> Machine<C> {
    /// Put the parts together. `pins` names the nets of the chip's pins.
    pub fn new(cpu: C, mem: C::Memory, chip: Chip, pins: BTreeMap<String, NetId>) -> Self {
        Machine { cpu, mem, chip, idle_period: 1, waiting: None, pins }
    }

    /// Build a chip and add it to a simulation.
    pub fn add_to(sim: &mut Sim, config: impl Into<C::Config>) -> Id<Self> {
        let machine = C::build(sim, config.into());
        sim.add(machine)
    }

    /// Load a firmware image and reset the core, as at power-on.
    pub fn load(&mut self, segments: &[Segment]) -> Result<(), LoadError> {
        self.mem.load(segments, &mut self.chip.io)?;
        self.reset();
        Ok(())
    }

    /// Reset the core.
    pub fn reset(&mut self) {
        self.cpu.reset(&mut self.mem);
    }

    /// The net of a pin, by name.
    pub fn pin(&self, name: &str) -> Option<NetId> {
        self.pins.get(name).copied()
    }

    /// The chip's pins and their nets, by name.
    pub fn pins(&self) -> impl Iterator<Item = (&str, NetId)> {
        self.pins.iter().map(|(name, &net)| (&name[..], net))
    }

    /// Core clock cycles since power-on.
    pub fn cycles(&self) -> u64 {
        self.cpu.now()
    }

    /// The next cycle at which something wakes the chip: a peripheral, or
    /// the core itself.
    fn wake_time(&self) -> Option<Time> {
        let cycle = [self.chip.io.wake(), self.cpu.next_event()].into_iter().flatten().min()?;
        Some(self.chip.clock.time_of_edge(cycle))
    }

    /// Do the next thing. Everything due at the current cycle has happened.
    fn advance(&mut self, sim: &mut Sim, me: DeviceId) -> Result<Activity, Fault> {
        let lines = self.chip.io.interrupts(self.cpu.now());
        let mut bus = CoreBus { mem: &mut self.mem, chip: &mut self.chip, sim, me };
        let step = self.cpu.advance(lines, &mut bus)?;
        Ok(self.activity(step))
    }

    /// What the core's step comes to for the simulation.
    fn activity(&mut self, step: Step) -> Activity {
        match step {
            Step::Running => Activity::Running,
            Step::Waiting(cycle, access) => {
                self.waiting = Some((cycle, access));
                Activity::Waiting(self.chip.clock.time_of_edge(cycle))
            }
            Step::Idle(period) => self.blocked(period),
        }
    }

    /// The core is idle. It is blocked unless an interrupt ends that now.
    fn blocked(&mut self, period: u64) -> Activity {
        if self.cpu.has_work(self.chip.io.interrupts(self.cpu.now())) {
            return Activity::Running;
        }
        self.idle_period = period;
        Activity::Blocked { wake: self.wake_time() }
    }

    /// Perform an access to the peripherals at `cycle`, in a round of the
    /// simulation's. An address no peripheral has is up to the memory.
    fn access(&mut self, cx: &mut DeviceCx, cycle: u64, access: IoAccess) -> Result<u32, Fault> {
        match self.chip.perform(cx, cycle, |io, bus| io.access(access, bus))? {
            Some(value) => Ok(value),
            None => self.mem.unclaimed(access),
        }
    }
}

impl<C: Core> Pollable for Machine<C> {
    fn poll(&mut self, cx: &mut DeviceCx) {
        self.chip.poll(cx);
        // Polling a blocked core unblocks it, so what is due now needs no
        // wake: the core sees it when it runs.
        if let Some(time) = self.wake_time().filter(|&time| time > cx.time) {
            cx.wake_at(time);
        }
    }
}

impl<C: Core> Device for Machine<C> {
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
            let activity = self.advance(sim, me)?;
            if activity != Activity::Running {
                return Ok(activity);
            }
            if self.chip.touched_io || self.cpu.now() >= limit {
                return Ok(Activity::Running);
            }
        }
    }

    fn resume(&mut self, cx: &mut DeviceCx) -> Result<Activity, Fault> {
        let (cycle, access) = self.waiting.take().expect("the core waits for an access");
        let answer = self.access(cx, cycle, access);
        let step = self.cpu.resume(answer, &mut self.mem)?;
        Ok(self.activity(step))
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
pub struct Standalone<C: Core> {
    pub sim: Sim,
    pub id: Id<Machine<C>>,
}

impl<C: Core> Standalone<C> {
    /// Put a chip built from `config` into a simulation of its own.
    pub fn new(config: impl Into<C::Config>) -> Self {
        Self::new_with(config.into(), |_, _| {})
    }

    /// Like [`Standalone::new`], for a chip that needs nets of the
    /// simulation: `describe` adds them, and to the config.
    pub fn new_with(
        mut config: C::Config,
        describe: impl FnOnce(&mut Sim, &mut C::Config),
    ) -> Self {
        let mut sim = Sim::new();
        describe(&mut sim, &mut config);
        let id = Machine::add_to(&mut sim, config);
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

    /// Change a driver at a future time. This is how a test puts a waveform
    /// on a net with exact timing.
    pub fn schedule_drive(&mut self, driver: DriverId, drive: Drive, time: Time) {
        self.sim.schedule_drive(driver, drive, time);
    }

    /// Do the next thing: take an interrupt, or execute one instruction. A
    /// core with nothing to do skips to the next event, if there is one.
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
        let machine = self.sim.get_mut(self.id);
        match access {
            IoAccess::Read(addr, size) => {
                if let Some(value) = machine.mem.debug_read(addr, size) {
                    return Ok(value);
                }
            }
            IoAccess::Write(addr, size, value) => {
                if let Some(result) = machine.mem.debug_write(addr, size, value) {
                    return result.map(|()| 0);
                }
            }
            IoAccess::WriteBit(..) => {}
        }
        let cycle = machine.cpu.now();
        let time = machine.chip.clock.time_of_edge(cycle);
        self.sim.settle(time, None)?;
        let value = self.sim.round_of(self.id, time, |machine, cx| {
            // The core may have something to do now: polling it lets it
            // look.
            cx.wake_at(time);
            machine.access(cx, cycle, access)
        })?;
        // A pin the chip just changed may be one a peripheral watches.
        self.sim.settle(time, None)?;
        Ok(value)
    }
}

impl<C: Core> Deref for Standalone<C> {
    type Target = Machine<C>;

    fn deref(&self) -> &Machine<C> {
        self.sim.get(self.id)
    }
}

impl<C: Core> DerefMut for Standalone<C> {
    fn deref_mut(&mut self) -> &mut Machine<C> {
        self.sim.get_mut(self.id)
    }
}
