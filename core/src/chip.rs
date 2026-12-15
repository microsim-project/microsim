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
//!   cycle. The core waits for it while everything due by then happens,
//!   and everything the access sets off at that instant happens before the
//!   core next reaches outside itself.
//! - A core that is asleep, or going round a loop that changes nothing,
//!   is blocked: time can skip ahead to whatever wakes it.

use std::any::Any;
use std::collections::BTreeMap;
use std::ops::{Deref, DerefMut};

use microsim_loader::{LoadError, Segment};

use crate::fault::Fault;
use crate::peripheral::{AddressMap, BusCx, PeripheralId, Peripherals, Size};
use crate::sim::net::{Drive, DriverId, NetId, Nets};
use crate::sim::{Activity, Clock, Device, DeviceCx, Id, Sim, Stop, Time};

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

/// Which peripherals to poll besides those that asked for it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Also {
    Nothing,
    /// The peripheral whose registers were accessed.
    One(PeripheralId),
    /// Something any of them may depend on has changed.
    All,
}

/// The peripherals, and what the chip keeps track of about them.
pub struct Io {
    pub peripherals: Peripherals,
    map: AddressMap,
    /// For each peripheral, the cycle it asked to be polled at when it was
    /// last polled.
    wakes: Vec<Option<u64>>,
    /// The earliest of them.
    wake: Option<u64>,
    /// The nets that peripherals watch.
    watched: Vec<Watched>,
    /// Every peripheral has been polled once.
    started: bool,
    /// For each peripheral, its interrupt requests as of its last poll.
    requests: Vec<Requests>,
    /// The cycle of the last poll, and the interrupt requests at that cycle
    /// and from the next one on. A flag raised at one edge requests its
    /// interrupt from the next.
    // TODO: check on Cortex-M0+ hardware how many cycles pass between a
    // peripheral raising its flag and the NVIC seeing the request. The
    // model makes it one, as on the AVR.
    lines: (u64, u32, u32),
    /// The peripherals to poll. Kept between polls to avoid allocating.
    due: Vec<PeripheralId>,
}

/// A net that peripherals watch.
struct Watched {
    net: NetId,
    /// The net's change count at the last poll of the chip.
    seen: u64,
    /// Who is polled when it changes.
    by: Vec<PeripheralId>,
}

/// What a peripheral said of its interrupt requests when it was last
/// polled.
#[derive(Clone, Copy, Default)]
struct Requests {
    /// The cycle of that poll.
    polled: u64,
    /// The requests at that cycle, one bit per line.
    now: u32,
    /// The requests from the cycle after, until it is polled again.
    next: u32,
}

impl Requests {
    fn at(self, cycle: u64) -> u32 {
        if cycle <= self.polled { self.now } else { self.next }
    }
}

impl Io {
    /// Peripherals at the addresses `map` gives them.
    pub fn new(peripherals: Peripherals, map: AddressMap) -> Io {
        Io {
            wakes: vec![None; peripherals.len()],
            wake: None,
            watched: Vec::new(),
            started: false,
            requests: vec![Requests::default(); peripherals.len()],
            peripherals,
            map,
            lines: (0, 0, 0),
            due: Vec::new(),
        }
    }

    /// Poll the peripherals that are due at `cx.cycle`, and those `also`
    /// names. The contract is with [`Peripheral::poll`]. `watch` collects
    /// nets the simulation has to start telling the chip about.
    ///
    /// Nothing here asks every peripheral anything, unless all of them are
    /// polled: a chip has dozens, and most of them have nothing to do at
    /// any one time.
    ///
    /// [`Peripheral::poll`]: crate::peripheral::Peripheral::poll
    fn poll(&mut self, cx: &mut BusCx, also: Also, watch: &mut Vec<NetId>) {
        let all = also == Also::All || !std::mem::replace(&mut self.started, true);
        let mut due = std::mem::take(&mut self.due);
        due.clear();
        if let Also::One(id) = also {
            due.push(id);
        }
        // Those whose cycle has come.
        if self.wake.is_some_and(|wake| wake <= cx.cycle) {
            let wakes = self.wakes.iter().zip(self.peripherals.ids());
            due.extend(
                wakes
                    .filter(|(wake, _)| wake.is_some_and(|wake| wake <= cx.cycle))
                    .map(|(_, id)| id),
            );
        }
        // Those that watch a net which has changed since the last poll.
        for watched in &mut self.watched {
            let count = cx.nets.changes(watched.net);
            if std::mem::replace(&mut watched.seen, count) != count {
                due.extend(&watched.by);
            }
        }
        if all {
            due.clear();
            due.extend(self.peripherals.ids());
        } else {
            // In the order of the peripherals, each once.
            due.sort_unstable();
            due.dedup();
        }

        for &id in &due {
            let index = id.index();
            let peripheral = self.peripherals.get_mut(id);
            peripheral.poll(cx);
            let (now, next) =
                (peripheral.interrupts(cx.cycle), peripheral.interrupts(cx.cycle + 1));
            self.requests[index] = Requests { polled: cx.cycle, now, next };
            let (wake, nets) = cx.take_requests();
            self.wakes[index] = wake;
            for net in nets {
                match self.watched.iter_mut().find(|watched| watched.net == net) {
                    Some(watched) if watched.by.contains(&id) => {}
                    Some(watched) => watched.by.push(id),
                    None => {
                        let seen = cx.nets.changes(net);
                        self.watched.push(Watched { net, seen, by: vec![id] });
                        watch.push(net);
                    }
                }
            }
        }
        self.due = due;

        let lines =
            |cycle| self.requests.iter().fold(0, |lines, requests| lines | requests.at(cycle));
        self.lines = (cx.cycle, lines(cx.cycle), lines(cx.cycle + 1));
        // A peripheral's requests change only when it is polled, so asking
        // all of them must give the same.
        debug_assert_eq!(
            (self.lines.1, self.lines.2),
            (self.ask(cx.cycle), self.ask(cx.cycle + 1)),
            "a peripheral's interrupt requests changed without it being polled, at cycle {}",
            cx.cycle
        );
        self.wake = self.wakes.iter().flatten().copied().min();
    }

    /// The interrupt requests at `cycle`, asking every peripheral.
    fn ask(&self, cycle: u64) -> u32 {
        let ids = self.peripherals.ids();
        ids.fold(0, |lines, id| lines | self.peripherals.get(id).interrupts(cycle))
    }

    /// Do something to the peripherals at `cx.cycle`, then poll those it
    /// concerns: `act` says which besides those that are due. All of them
    /// are polled if it changed the clock or what they share. Returns what
    /// `act` did, the change of the clock it asked for, and the cycles to
    /// halt the core for.
    fn perform<R>(
        &mut self,
        cx: &mut BusCx,
        watch: &mut Vec<NetId>,
        act: impl FnOnce(&mut Io, &mut BusCx) -> (R, Also),
    ) -> (R, Option<(u64, u64)>, u64) {
        let (result, also) = act(self, cx);
        let frequency = cx.take_frequency();
        let halt = cx.take_halt();
        let changed = cx.take_shared_changed() || frequency.is_some();
        self.poll(cx, if changed { Also::All } else { also }, watch);
        assert!(cx.take_frequency().is_none(), "only a register write changes the clock");
        assert_eq!(cx.take_halt(), 0, "only a register access halts the core");
        assert!(
            !cx.take_shared_changed(),
            "only a register access changes what the peripherals share"
        );
        (result, frequency, halt)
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

    /// Access a peripheral's register. The value is `None` if no
    /// peripheral has the address.
    fn access(&mut self, access: IoAccess, cx: &mut BusCx) -> (Result<Option<u32>, Fault>, Also) {
        let Some(id) = self.map.find(access.addr()) else { return (Ok(None), Also::Nothing) };
        let peripheral = self.peripherals.get_mut(id);
        let result = match access {
            IoAccess::Read(addr, size) => peripheral.read(addr, size, cx).map(Some),
            IoAccess::Write(addr, size, value) => {
                peripheral.write(addr, size, value, cx).map(|()| Some(0))
            }
            IoAccess::WriteBit(addr, bit, value) => {
                peripheral.write_bit(addr, bit, value, cx).map(|()| Some(0))
            }
        };
        (result, Also::One(id))
    }

    /// Tell every peripheral that the core has entered the handler for
    /// `vector`, for those that clear their flag then.
    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) -> ((), Also) {
        for id in self.peripherals.ids() {
            self.peripherals.get_mut(id).acknowledge(vector, cx);
        }
        ((), Also::All)
    }
}

/// Everything on the chip except the core and its memory.
pub struct Chip {
    pub io: Io,
    /// The core clock, which is also what the peripherals count.
    clock: Clock,
    /// What the peripherals share. See [`BusCx::shared`].
    shared: Box<dyn Any + Send>,
    /// Cycles for which the instruction being executed asked to halt the
    /// core after it. See [`BusCx::halt_core`].
    halt: u64,
    /// Kept between uses to avoid allocating.
    watch: Vec<NetId>,
}

impl Chip {
    /// Peripherals, counting a clock that starts at `hz`, and sharing
    /// nothing.
    pub fn new(io: Io, hz: u64) -> Chip {
        Chip { io, clock: Clock::new(hz), shared: Box::new(()), halt: 0, watch: Vec::new() }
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

    /// Do something to the peripherals at `cycle`, then poll those it
    /// concerns. What they ask for goes into `cx`, as when the chip is
    /// polled.
    fn perform<R>(
        &mut self,
        cx: &mut DeviceCx,
        cycle: u64,
        act: impl FnOnce(&mut Io, &mut BusCx) -> (R, Also),
    ) -> R {
        let mut watch = std::mem::take(&mut self.watch);
        let mut bus =
            BusCx::new(cycle, cx.nets, &self.clock, cx.effects).with_shared(&mut *self.shared);
        let (result, frequency, halt) = self.io.perform(&mut bus, &mut watch, act);
        self.halt += halt;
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

    /// Poll the peripherals that are due at `cx.time`.
    fn poll(&mut self, cx: &mut DeviceCx) {
        let cycle = self.clock.edge_at_or_after(cx.time);
        self.perform(cx, cycle, |_, _| ((), Also::Nothing));
    }
}

/// What the next step of a core did.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Step {
    Running,
    /// The instruction waits for the chip to do something at this cycle.
    /// [`Core::resume`] carries on with the answer.
    Waiting(u64, Request),
    /// The core is asleep, or going round a loop of this many cycles that
    /// changes nothing. It may only skip time in multiples of it: 1 when
    /// asleep.
    Idle(u64),
}

/// What a core that waits asks of the rest of the chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Request {
    /// An access to a peripheral. The answer is what a read reads.
    Access(IoAccess),
    /// The core has entered the handler for this vector: the peripherals
    /// are told, for those that clear their flag then. The answer is 0.
    Acknowledge(u32),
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
    /// `lines` are the interrupt requests at the current cycle. `io` is
    /// there to look at, not to access: an access is a [`Step::Waiting`].
    fn advance(&mut self, lines: u32, mem: &mut Self::Memory, io: &Io) -> Result<Step, Fault>;

    /// Carry on with the instruction that [`Core::advance`], or this,
    /// left waiting, with what the request came to.
    fn resume(
        &mut self,
        answer: Result<u32, Fault>,
        mem: &mut Self::Memory,
        io: &Io,
    ) -> Result<Step, Fault>;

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
    /// What the instruction being executed waits for, and its cycle.
    waiting: Option<(u64, Request)>,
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
    fn advance(&mut self) -> Result<Activity, Fault> {
        let lines = self.chip.io.interrupts(self.cpu.now());
        let step = self.cpu.advance(lines, &mut self.mem, &self.chip.io)?;
        Ok(self.activity(step))
    }

    /// What the core's step comes to for the simulation.
    fn activity(&mut self, step: Step) -> Activity {
        if let Step::Waiting(cycle, request) = step {
            self.waiting = Some((cycle, request));
            return Activity::Waiting(self.chip.clock.time_of_edge(cycle));
        }
        // The instruction is over: a halt it asked for starts now.
        let halt = std::mem::take(&mut self.chip.halt);
        if halt > 0 {
            self.cpu.skip_until(self.cpu.now() + halt);
        }
        match step {
            Step::Idle(period) => self.blocked(period),
            _ => Activity::Running,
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

impl<C: Core> Device for Machine<C> {
    fn poll(&mut self, cx: &mut DeviceCx) {
        self.chip.poll(cx);
        // Polling a blocked core unblocks it, so what is due now needs no
        // wake: the core sees it when it runs.
        if let Some(time) = self.wake_time().filter(|&time| time > cx.time) {
            cx.wake_at(time);
        }
    }

    fn local_time(&self) -> Option<Time> {
        Some(self.chip.clock.time_of_edge(self.cpu.now()))
    }

    fn step(&mut self) -> Result<Activity, Fault> {
        self.advance()
    }

    fn execute(&mut self, limit: Time) -> Result<Activity, Fault> {
        // Until the core waits for the chip, nothing outside it can change,
        // so neither can the limit, in cycles.
        let limit = self.chip.clock.edge_at_or_after(limit);
        loop {
            let activity = self.advance()?;
            if activity != Activity::Running || self.cpu.now() >= limit {
                return Ok(activity);
            }
        }
    }

    fn resume(&mut self, cx: &mut DeviceCx) -> Result<Activity, Fault> {
        let (cycle, request) = self.waiting.take().expect("the core waits for the chip");
        let answer = match request {
            Request::Access(access) => self.access(cx, cycle, access),
            Request::Acknowledge(vector) => {
                self.chip.perform(cx, cycle, |io, bus| io.acknowledge(vector, bus));
                Ok(0)
            }
        };
        let step = self.cpu.resume(answer, &mut self.mem, &self.chip.io)?;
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
        self.sim.settle(time)?;
        let value = self.sim.round_of(self.id, time, |machine, cx| {
            // The core may have something to do now: polling it lets it
            // look.
            cx.wake_at(time);
            machine.access(cx, cycle, access)
        })?;
        // A pin the chip just changed may be one a peripheral watches.
        self.sim.settle(time)?;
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::peripheral::{MemoryMapped, Peripheral};

    /// A peripheral that records the cycles it is polled at.
    #[derive(Default)]
    struct Probe {
        polls: Vec<u64>,
        /// The cycle to ask to be polled at, while it is still to come.
        wake: Option<u64>,
        watch: Option<NetId>,
        /// Requests interrupt 0 after this cycle.
        raised: Option<u64>,
        acknowledged: Vec<u32>,
    }

    const SHARE: u32 = 1;
    const CLOCK: u32 = 2;

    impl MemoryMapped for Probe {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
            Ok(0)
        }

        /// Writing [`SHARE`] changes what the peripherals share, and
        /// writing [`CLOCK`] the clock.
        fn write(&mut self, _: u32, _: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
            match value {
                SHARE => *cx.shared_mut::<u32>() += 1,
                CLOCK => cx.set_frequency(cx.cycle, 2_000_000),
                _ => {}
            }
            Ok(())
        }
    }

    impl Peripheral for Probe {
        fn poll(&mut self, cx: &mut BusCx) {
            self.polls.push(cx.cycle);
            if let Some(wake) = self.wake.filter(|&wake| wake > cx.cycle) {
                cx.wake_at(wake);
            }
            if let Some(net) = self.watch {
                cx.watch(net);
            }
        }

        fn interrupts(&self, cycle: u64) -> u32 {
            u32::from(self.raised.is_some_and(|raised| cycle > raised))
        }

        fn acknowledge(&mut self, vector: u32, _: &mut BusCx) {
            self.acknowledged.push(vector);
        }
    }

    /// Two probes, at addresses 0x10 and 0x20, with a net to watch.
    struct Bench {
        io: Io,
        nets: Nets,
        clock: Clock,
        shared: u32,
        net: NetId,
        driver: DriverId,
        ids: [PeripheralId; 2],
        /// The nets the simulation was asked to tell the chip about.
        watched: Vec<NetId>,
    }

    impl Bench {
        /// The probes as given, each polled once at cycle 0.
        fn new(first: Probe, second: Probe) -> Bench {
            Self::with(|_| (first, second))
        }

        /// Probes that may watch the bench's net.
        fn with(probes: impl FnOnce(NetId) -> (Probe, Probe)) -> Bench {
            let mut nets = Nets::new();
            let net = nets.add("NET");
            let driver = nets.add_driver(net);
            let (first, second) = probes(net);
            let mut peripherals = Peripherals::new();
            let ids = [peripherals.push("FIRST", first), peripherals.push("SECOND", second)];
            let mut map = AddressMap::new();
            map.claim(0x10, 0x13, ids[0]);
            map.claim(0x20, 0x23, ids[1]);
            let io = Io::new(peripherals, map);
            let clock = Clock::new(1_000_000);
            let mut bench =
                Bench { io, nets, clock, shared: 0, net, driver, ids, watched: Vec::new() };
            bench.at(0, |_, _| ((), Also::Nothing));
            bench
        }

        /// Do something to the peripherals at `cycle`, as the chip does.
        fn at<R>(&mut self, cycle: u64, act: impl FnOnce(&mut Io, &mut BusCx) -> (R, Also)) -> R {
            let mut effects = Vec::new();
            let mut cx = BusCx::new(cycle, &self.nets, &self.clock, &mut effects)
                .with_shared(&mut self.shared);
            self.io.perform(&mut cx, &mut self.watched, act).0
        }

        /// Poll at `cycle`, as the chip does when the simulation polls it.
        fn poll(&mut self, cycle: u64) {
            self.at(cycle, |_, _| ((), Also::Nothing));
        }

        fn write(&mut self, cycle: u64, addr: u32, value: u32) {
            let access = IoAccess::Write(addr, Size::Word, value);
            assert_eq!(self.at(cycle, |io, cx| io.access(access, cx)), Ok(Some(0)));
        }

        /// The cycles each probe was polled at.
        fn polls(&self) -> [&[u64]; 2] {
            self.ids.map(|id| &self.io.peripherals.typed::<Probe>(id).polls[..])
        }
    }

    #[test]
    fn every_peripheral_is_polled_once_at_the_start() {
        let mut bench = Bench::new(Probe::default(), Probe::default());
        assert_eq!(bench.polls(), [[0], [0]]);
        bench.poll(1);
        assert_eq!(bench.polls(), [[0], [0]], "and not again without a reason");
    }

    #[test]
    fn a_peripheral_is_polled_at_the_cycle_it_asked_for() {
        let mut bench = Bench::new(Probe { wake: Some(10), ..Probe::default() }, Probe::default());
        assert_eq!(bench.io.wake(), Some(10));
        bench.poll(9);
        assert_eq!(bench.polls(), [[0], [0]]);
        bench.poll(10);
        assert_eq!(bench.polls(), [&[0, 10][..], &[0]]);
        assert_eq!(bench.io.wake(), None, "it asked for nothing more");
    }

    /// A poll for another reason leaves what the others asked for in place.
    #[test]
    fn a_peripheral_that_is_not_polled_keeps_the_cycle_it_asked_for() {
        let mut bench = Bench::new(Probe { wake: Some(10), ..Probe::default() }, Probe::default());
        bench.write(5, 0x20, 0);
        assert_eq!(bench.polls(), [&[0][..], &[0, 5]]);
        assert_eq!(bench.io.wake(), Some(10));
    }

    #[test]
    fn a_peripheral_is_polled_when_a_net_it_watches_changes() {
        let mut bench =
            Bench::with(|net| (Probe::default(), Probe { watch: Some(net), ..Probe::default() }));
        assert_eq!(bench.watched, [bench.net], "the simulation is asked to tell the chip");
        bench.poll(3);
        assert_eq!(bench.polls(), [[0], [0]], "the net has not changed");

        bench.nets.drive(bench.driver, Drive::High, Time::from_us(4));
        bench.poll(4);
        assert_eq!(bench.polls(), [&[0][..], &[0, 4]]);
        bench.poll(5);
        assert_eq!(bench.polls(), [&[0][..], &[0, 4]], "one poll for one change");
        assert_eq!(bench.watched, [bench.net], "asking again asks the simulation once");
    }

    #[test]
    fn an_access_polls_the_peripheral_it_goes_to_and_no_other() {
        let mut bench = Bench::new(Probe::default(), Probe::default());
        bench.write(7, 0x10, 0);
        assert_eq!(bench.polls(), [&[0, 7][..], &[0]]);
        let read = IoAccess::Read(0x20, Size::Word);
        assert_eq!(bench.at(8, |io, cx| io.access(read, cx)), Ok(Some(0)));
        assert_eq!(bench.polls(), [&[0, 7][..], &[0, 8]]);
    }

    #[test]
    fn an_access_to_an_address_nobody_has_polls_nobody() {
        let mut bench = Bench::new(Probe::default(), Probe::default());
        let read = IoAccess::Read(0x30, Size::Word);
        assert_eq!(bench.at(8, |io, cx| io.access(read, cx)), Ok(None));
        assert_eq!(bench.polls(), [[0], [0]]);
    }

    #[test]
    fn a_write_that_changes_what_the_peripherals_share_polls_them_all() {
        let mut bench = Bench::new(Probe::default(), Probe::default());
        bench.write(7, 0x10, SHARE);
        assert_eq!(bench.shared, 1);
        assert_eq!(bench.polls(), [[0, 7], [0, 7]]);
    }

    #[test]
    fn a_write_that_changes_the_clock_polls_them_all() {
        let mut bench = Bench::new(Probe::default(), Probe::default());
        let access = IoAccess::Write(0x10, Size::Word, CLOCK);
        let mut effects = Vec::new();
        let mut cx =
            BusCx::new(7, &bench.nets, &bench.clock, &mut effects).with_shared(&mut bench.shared);
        let (_, frequency, _) =
            bench.io.perform(&mut cx, &mut bench.watched, |io, cx| io.access(access, cx));
        assert_eq!(frequency, Some((7, 2_000_000)));
        assert_eq!(bench.polls(), [[0, 7], [0, 7]]);
    }

    #[test]
    fn entering_an_interrupt_handler_tells_and_polls_them_all() {
        let mut bench = Bench::new(Probe::default(), Probe::default());
        bench.at(7, |io, cx| io.acknowledge(3, cx));
        assert_eq!(bench.polls(), [[0, 7], [0, 7]]);
        for id in bench.ids {
            assert_eq!(bench.io.peripherals.typed::<Probe>(id).acknowledged, [3]);
        }
    }

    /// A flag raised at one edge requests its interrupt from the next, and
    /// goes on doing so while other peripherals are polled and its own is
    /// not: the chip remembers what the peripheral said last.
    #[test]
    fn a_peripheral_that_is_not_polled_keeps_its_interrupt_requests() {
        let raises = Probe { wake: Some(5), raised: Some(5), ..Probe::default() };
        let mut bench = Bench::new(raises, Probe::default());
        bench.poll(5);
        assert_eq!((bench.io.interrupts(5), bench.io.interrupts(6)), (0, 1));
        bench.write(9, 0x20, 0);
        assert_eq!(bench.polls(), [&[0, 5][..], &[0, 9]]);
        assert_eq!((bench.io.interrupts(9), bench.io.interrupts(10)), (1, 1));
    }

    /// The chip wakes the core for a request that starts at the cycle
    /// after a poll.
    #[test]
    fn a_request_from_the_next_cycle_on_is_a_reason_to_look_again() {
        let raises = Probe { wake: Some(5), raised: Some(5), ..Probe::default() };
        let mut bench = Bench::new(raises, Probe::default());
        assert_eq!(bench.io.wake(), Some(5));
        bench.poll(5);
        assert_eq!(bench.io.wake(), Some(6));
        bench.poll(6);
        assert_eq!(bench.io.wake(), None);
    }

    /// A peripheral's requests may change only when it is polled. One
    /// that changes them at a later cycle without asking to be polled then
    /// is caught, in builds that check.
    #[test]
    #[cfg(debug_assertions)]
    #[should_panic(expected = "interrupt requests changed without it being polled")]
    fn a_request_that_changes_without_a_poll_is_caught() {
        let mut bench = Bench::new(Probe { raised: Some(5), ..Probe::default() }, Probe::default());
        bench.write(7, 0x20, 0);
    }
}
