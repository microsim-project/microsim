//! The simulation root: it owns the timeline, the nets, the clocks, all
//! devices and all tasks.
//!
//! # How things run
//!
//! Behaviour is written as tasks (see [`super::task`]) or as devices that
//! are woken ([`Wakeable`]). Neither changes shared state directly. When
//! one runs it gets a read-only view of the nets and clocks, and what it
//! wants changed becomes a list of [`Effect`]s. The root runs everything
//! that has something to do at an instant, and only then applies what was
//! asked for. Two things that run at the same instant therefore cannot see
//! each other's changes, and the order in which they run does not matter.
//!
//! Applying effects can change a net that something else waits on. That is
//! then run at the same instant, and so on until nothing is left to do:
//! only then does time move on. Each such round is what VHDL calls a delta
//! cycle.
//!
//! A stimulus scheduled from outside for some instant is applied before
//! anything runs at that instant, so everything sees it.
//!
//! # Waiting
//!
//! Waiting "n clock cycles" means waiting for an edge of a clock, not for
//! a time. The root turns the edge into one event on the queue, and moves
//! that event if the clock's frequency changes.
//!
//! # CPUs
//!
//! A device that executes code is "active": it has its own position on the
//! timeline and is given the root to work with while it executes, because a
//! bus access has to see the world as it is at that moment and act on it
//! before the next instruction.
//!
//! With more than one CPU, the one that is furthest behind runs next, up to
//! the time of the next one. Its last instruction may overshoot that by a
//! few cycles, and the other CPU then sees those few cycles of its effects
//! early.
// TODO: bound or remove that overshoot before two CPUs talk to each other.

use std::any::Any;
use std::cell::RefCell;
use std::future::Future;
use std::marker::PhantomData;
use std::pin::Pin;
use std::rc::Rc;
use std::task::{Context, Waker};

use super::net::{Drive, DriverId, NetId, Nets};
use super::task::{Request, Scope, Signal, Task, TaskCx, TaskId, View};
use super::{Clock, EventId, Scheduler, Time};
use crate::fault::Fault;

/// Rounds at one instant before the simulation is declared stuck.
const MAX_DELTA_CYCLES: u32 = 10_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ClockId(u32);

impl ClockId {
    /// Find this clock among the simulation's clocks.
    pub fn of(self, clocks: &[Clock]) -> &Clock {
        &clocks[self.0 as usize]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct DeviceId(u32);

/// A typed reference to a device in the simulation.
pub struct Id<T> {
    device: DeviceId,
    marker: PhantomData<fn() -> T>,
}

impl<T> Clone for Id<T> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<T> Copy for Id<T> {}

impl<T> Id<T> {
    pub fn device(self) -> DeviceId {
        self.device
    }
}

/// A change to shared state that a task or device asks the root to make.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Effect {
    Drive { driver: DriverId, drive: Drive, time: Time },
    /// Change a clock's frequency from the given edge onwards.
    SetFrequency { clock: ClockId, from_edge: u64, hz: u64 },
}

/// Why a device is being woken.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Reason {
    /// The clock edge it asked for has arrived.
    Edge,
    /// A net it watches changed.
    Net(NetId),
    /// Tasks that belong to it have run, and may have changed state they
    /// share with it.
    Tasks,
}

/// What a device may look at, and where it puts what it wants changed.
pub struct DeviceCx<'a> {
    pub time: Time,
    pub nets: &'a Nets,
    pub clocks: &'a [Clock],
    pub effects: &'a mut Vec<Effect>,
}

impl DeviceCx<'_> {
    pub fn clock(&self, id: ClockId) -> &Clock {
        id.of(self.clocks)
    }
}

/// The same for a part of a device that counts cycles of one clock, such
/// as a peripheral of a microcontroller.
pub struct Cx<'a> {
    /// The cycle of the clock being processed.
    pub cycle: u64,
    pub nets: &'a Nets,
    pub clock: &'a Clock,
    pub effects: &'a mut Vec<Effect>,
}

impl Cx<'_> {
    /// Change a driver at the cycle being processed.
    pub fn drive(&mut self, driver: DriverId, drive: Drive) {
        self.drive_at(driver, drive, self.cycle);
    }

    /// Change a driver at the given cycle.
    pub fn drive_at(&mut self, driver: DriverId, drive: Drive, cycle: u64) {
        self.effects.push(Effect::Drive { driver, drive, time: self.clock.time_of_edge(cycle) });
    }
}

/// The part of a device that reacts to events.
pub trait Wakeable {
    fn wake(&mut self, reason: Reason, cx: &mut DeviceCx);

    /// The clock edge at which this device next wants to be woken. Asked
    /// after every wake; the answer replaces the previous one.
    fn next_wake(&mut self, clocks: &[Clock], time: Time) -> Option<(ClockId, u64)>;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Activity {
    Running,
    /// Nothing to execute until an event arrives: asleep, or in a loop that
    /// jumps to itself.
    Blocked,
}

pub trait Device: Wakeable + Any {
    /// Where an active device (a CPU) is on the timeline. Passive devices
    /// only react to events and return `None`.
    fn local_time(&self, _clocks: &[Clock]) -> Option<Time> {
        None
    }

    /// Execute one step: an instruction or an interrupt entry.
    fn step(&mut self, _sim: &mut Sim, _me: DeviceId) -> Result<Activity, Fault> {
        unreachable!("only active devices are stepped")
    }

    /// Execute until `limit`, or until blocked, or until the device has
    /// changed something the root must look at.
    fn execute(&mut self, _sim: &mut Sim, _me: DeviceId, _limit: Time) -> Result<Activity, Fault> {
        unreachable!("only active devices are executed")
    }

    /// Let time pass while blocked, to at least `until`. Called before the
    /// device executes again after it reported being blocked.
    fn idle_until(&mut self, _clocks: &[Clock], _until: Time) {}
}

/// Why a run returned without a fault.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stop {
    /// Nothing can happen any more: every CPU is blocked and no event is
    /// pending.
    Halted,
    /// The deadline was reached first.
    Deadline,
    /// A task asked for the run to end.
    Requested,
}

#[derive(Clone, Copy)]
enum Event {
    Wake(DeviceId),
    Task(TaskId),
    /// A stimulus scheduled from outside the simulation.
    Drive { driver: DriverId, drive: Drive },
}

/// The clock edge a device is waiting for, and its event on the queue.
struct PendingWake {
    clock: ClockId,
    edge: u64,
    event: EventId,
}

/// Who is told when a net changes.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Watcher {
    Device(DeviceId),
    Task(TaskId),
}

struct TaskSlot {
    /// `None` once the task has finished.
    future: Option<Pin<Box<dyn Future<Output = ()>>>>,
    /// The device that is told when this task has run.
    owner: Option<DeviceId>,
    /// The events on the queue that will run this task.
    timers: Vec<Timer>,
}

struct Timer {
    event: EventId,
    /// For a wait on a clock: the edge, so that the event can be moved when
    /// the clock changes.
    edge: Option<(ClockId, u64)>,
}

/// The device that is executing right now. It is not in its slot, so the
/// root reaches it through this.
pub type Running<'a> = Option<(DeviceId, &'a mut dyn Wakeable)>;

/// What runs in one round.
#[derive(Default)]
struct Batch {
    devices: Vec<(DeviceId, Reason)>,
    tasks: Vec<TaskId>,
}

pub struct Sim {
    nets: Nets,
    clocks: Vec<Clock>,
    queue: Scheduler<Event>,
    /// A slot is empty while its device is being built or is executing.
    devices: Vec<Option<Box<dyn Device>>>,
    wakes: Vec<Option<PendingWake>>,
    tasks: Vec<TaskSlot>,
    scope: Rc<Scope>,
    watchers: Vec<(NetId, Watcher)>,
    /// Devices whose tasks have run and that have not been told yet.
    notify: Vec<DeviceId>,
    /// The time up to which everything has been processed.
    now: Time,
    /// Counts the rounds `settle` has run. A blocked device stays blocked
    /// for as long as this does not change.
    epoch: u64,
    /// Kept between uses to avoid allocating.
    scratch: Vec<Effect>,
    batch: Batch,
    next_wakes: Vec<(DeviceId, Option<(ClockId, u64)>)>,
}

impl Default for Sim {
    fn default() -> Self {
        Self::new()
    }
}

fn push_unique<T: PartialEq>(list: &mut Vec<T>, item: T) {
    if !list.contains(&item) {
        list.push(item);
    }
}

impl Sim {
    pub fn new() -> Self {
        Sim {
            nets: Nets::new(),
            clocks: Vec::new(),
            queue: Scheduler::new(),
            devices: Vec::new(),
            wakes: Vec::new(),
            tasks: Vec::new(),
            scope: Rc::new(Scope::new()),
            watchers: Vec::new(),
            notify: Vec::new(),
            now: Time::ZERO,
            epoch: 0,
            scratch: Vec::new(),
            batch: Batch::default(),
            next_wakes: Vec::new(),
        }
    }

    // ---- building ----

    pub fn add_clock(&mut self, hz: u64) -> ClockId {
        self.clocks.push(Clock::new(hz));
        ClockId(self.clocks.len() as u32 - 1)
    }

    pub fn add<T: Device>(&mut self, device: T) -> Id<T> {
        self.add_with(|_, _| device)
    }

    /// Add a device that needs the simulation, or its own id, to be built:
    /// to spawn its tasks, for instance.
    pub fn add_with<T: Device>(&mut self, build: impl FnOnce(&mut Sim, DeviceId) -> T) -> Id<T> {
        let index = self.devices.len();
        let id = DeviceId(index as u32);
        self.devices.push(None);
        self.wakes.push(None);
        let mut device = build(self, id);
        let first_wake = device.next_wake(&self.clocks, self.now);
        self.devices[index] = Some(Box::new(device));
        self.set_wake(id, first_wake);
        Id { device: id, marker: PhantomData }
    }

    pub fn add_net(&mut self, name: impl Into<String>) -> NetId {
        self.nets.add(name)
    }

    pub fn add_driver(&mut self, net: NetId) -> DriverId {
        self.nets.add_driver(net)
    }

    /// Wake `device` whenever `net` changes.
    pub fn watch(&mut self, net: NetId, device: DeviceId) {
        self.nets.watch(net);
        self.watchers.push((net, Watcher::Device(device)));
    }

    /// Start a task. It first runs at the current instant, the next time
    /// the simulation runs.
    pub fn spawn<T, F>(&mut self, task: impl FnOnce(TaskCx) -> F) -> Task<T>
    where
        T: 'static,
        F: Future<Output = T> + 'static,
    {
        self.spawn_inner(None, task)
    }

    /// Start a task that is part of a device. The device is woken with
    /// [`Reason::Tasks`] every time the task has run, so that it can act on
    /// what the task did to the state they share.
    pub fn spawn_for<T, F>(&mut self, owner: DeviceId, task: impl FnOnce(TaskCx) -> F) -> Task<T>
    where
        T: 'static,
        F: Future<Output = T> + 'static,
    {
        self.spawn_inner(Some(owner), task)
    }

    fn spawn_inner<T, F>(&mut self, owner: Option<DeviceId>, task: impl FnOnce(TaskCx) -> F) -> Task<T>
    where
        T: 'static,
        F: Future<Output = T> + 'static,
    {
        let id = TaskId(self.tasks.len() as u32);
        let result = Rc::new(RefCell::new(None));
        let future = task(self.cx());
        let store = result.clone();
        let future = Box::pin(async move {
            let value = future.await;
            *store.borrow_mut() = Some(value);
        });
        self.tasks.push(TaskSlot { future: Some(future), owner, timers: Vec::new() });
        self.scope.ready.borrow_mut().push(id);
        Task { id, result }
    }

    /// A handle to the simulation for code that runs inside tasks.
    pub fn cx(&self) -> TaskCx {
        TaskCx { scope: self.scope.clone() }
    }

    /// A new signal, for telling tasks that something happened.
    pub fn signal(&self) -> Signal {
        Signal::new(self.scope.clone())
    }

    // ---- access ----

    pub fn now(&self) -> Time {
        self.now
    }

    pub fn clock(&self, id: ClockId) -> &Clock {
        id.of(&self.clocks)
    }

    pub fn clocks(&self) -> &[Clock] {
        &self.clocks
    }

    pub fn nets(&self) -> &Nets {
        &self.nets
    }

    pub fn nets_mut(&mut self) -> &mut Nets {
        &mut self.nets
    }

    pub fn get<T: Device>(&self, id: Id<T>) -> &T {
        let device: &dyn Any = self.devices[id.device.0 as usize].as_deref().expect("device is executing");
        device.downcast_ref().expect("device has the type of its id")
    }

    pub fn get_mut<T: Device>(&mut self, id: Id<T>) -> &mut T {
        let device: &mut dyn Any = self.devices[id.device.0 as usize].as_deref_mut().expect("device is executing");
        device.downcast_mut().expect("device has the type of its id")
    }

    // ---- stimuli from outside ----

    /// Change a driver now.
    pub fn drive(&mut self, driver: DriverId, drive: Drive) {
        self.nets.drive(driver, drive, self.now);
    }

    /// Change a driver at a future time. This is how a test puts a waveform
    /// on a net with exact timing.
    pub fn schedule_drive(&mut self, driver: DriverId, drive: Drive, time: Time) {
        assert!(time >= self.now, "cannot schedule a change in the past");
        self.queue.schedule(time, Event::Drive { driver, drive });
    }

    // ---- the event loop ----

    /// Whether something is waiting to run at the current instant.
    fn has_work_now(&self) -> bool {
        self.nets.has_changes() || !self.notify.is_empty() || !self.scope.ready.borrow().is_empty()
    }

    /// Process everything due at or before `time`, in time order, until
    /// nothing is left to do at each instant.
    ///
    /// At one instant this goes in rounds. Everything with something to do
    /// in a round sees the same state; what it asks for is applied together
    /// at the end of the round. What that sets off runs in the next round,
    /// at the same instant.
    pub fn settle(&mut self, time: Time, mut running: Running<'_>) -> Result<(), Fault> {
        let mut rounds = 0;
        let mut round_time = self.now;
        let mut batch = std::mem::take(&mut self.batch);
        loop {
            batch.devices.clear();
            batch.tasks.clear();
            let round_at;
            if self.has_work_now() {
                round_at = self.now;
                while let Some(net) = self.nets.take_change() {
                    for &(watched, watcher) in &self.watchers {
                        match watcher {
                            _ if watched != net => {}
                            Watcher::Device(device) => push_unique(&mut batch.devices, (device, Reason::Net(net))),
                            Watcher::Task(task) => push_unique(&mut batch.tasks, task),
                        }
                    }
                }
                for device in self.notify.drain(..) {
                    push_unique(&mut batch.devices, (device, Reason::Tasks));
                }
                for task in self.scope.ready.borrow_mut().drain(..) {
                    push_unique(&mut batch.tasks, task);
                }
            } else if let Some(at) = self.queue.next_time().filter(|&at| at <= time) {
                round_at = at;
                self.now = self.now.max(at);
                // Everything else on the queue is later, so this takes
                // exactly the events of this instant.
                while let Some((_, event)) = self.queue.pop_due(at) {
                    match event {
                        // A stimulus is part of the state that everything
                        // running at this instant sees.
                        Event::Drive { driver, drive } => self.nets.drive(driver, drive, at),
                        Event::Wake(device) => {
                            self.wakes[device.0 as usize] = None;
                            batch.devices.push((device, Reason::Edge));
                        }
                        Event::Task(task) => push_unique(&mut batch.tasks, task),
                    }
                }
            } else {
                break;
            }
            self.evaluate(&batch, round_at, &mut running);
            self.epoch += 1;

            if self.now > round_time {
                round_time = self.now;
                rounds = 0;
            }
            rounds += 1;
            if rounds > MAX_DELTA_CYCLES {
                return Err(Fault::Oscillation { time: self.now });
            }
        }
        self.batch = batch;
        self.now = self.now.max(time);
        Ok(())
    }

    /// One round: run the given devices and tasks against the state as it
    /// is, then apply everything they asked for.
    fn evaluate(&mut self, batch: &Batch, time: Time, running: &mut Running<'_>) {
        let mut effects = std::mem::take(&mut self.scratch);
        let mut next_wakes = std::mem::take(&mut self.next_wakes);
        {
            let view = View { time, nets: &self.nets, clocks: &self.clocks };
            for &(device, reason) in &batch.devices {
                let target: &mut dyn Wakeable = match running {
                    Some((id, running)) if *id == device => &mut **running,
                    _ => self.devices[device.0 as usize].as_deref_mut().expect("a device was woken while it executes"),
                };
                target.wake(reason, &mut DeviceCx { time, nets: view.nets, clocks: view.clocks, effects: &mut effects });
                next_wakes.push((device, target.next_wake(view.clocks, time)));
            }

            let (tasks, queue, watchers, notify, scope) =
                (&mut self.tasks, &mut self.queue, &mut self.watchers, &mut self.notify, &self.scope);
            scope.enter(&view, || {
                for &id in &batch.tasks {
                    let task = &mut tasks[id.0 as usize];
                    let Some(future) = task.future.as_mut() else { continue };
                    // Whatever it was waiting for, it will say again what
                    // it waits for now.
                    for timer in task.timers.drain(..) {
                        queue.cancel(timer.event);
                    }
                    watchers.retain(|&(_, watcher)| watcher != Watcher::Task(id));

                    scope.current.set(Some(id));
                    let finished = future.as_mut().poll(&mut Context::from_waker(Waker::noop())).is_ready();
                    scope.current.set(None);
                    if finished {
                        task.future = None;
                    }
                    if let Some(owner) = task.owner {
                        push_unique(notify, owner);
                    }
                }
            });
        }
        // A task that now waits for a net must hear of changes made by
        // this very round, so the nets are watched before anything is
        // applied.
        let mut requests = std::mem::take(&mut *self.scope.requests.borrow_mut());
        for &(id, ref request) in &requests {
            if let Request::Net(net) = *request {
                self.nets.watch(net);
                push_unique(&mut self.watchers, (net, Watcher::Task(id)));
            }
        }

        effects.append(&mut self.scope.effects.borrow_mut());
        self.apply(&mut effects);
        self.scratch = effects;

        for (device, next) in next_wakes.drain(..) {
            self.set_wake(device, next);
        }
        self.next_wakes = next_wakes;

        // Waits for a time or a clock edge are arranged after the effects,
        // so that they use the clocks as they are from now on.
        for (id, request) in requests.drain(..) {
            let task = &mut self.tasks[id.0 as usize];
            if task.future.is_none() {
                continue;
            }
            match request {
                Request::Time(time) => {
                    let event = self.queue.schedule(time, Event::Task(id));
                    task.timers.push(Timer { event, edge: None });
                }
                Request::Edge(clock, edge) => {
                    let event = self.queue.schedule(clock.of(&self.clocks).time_of_edge(edge), Event::Task(id));
                    task.timers.push(Timer { event, edge: Some((clock, edge)) });
                }
                Request::Net(_) => {}
            }
        }
        *self.scope.requests.borrow_mut() = requests;
    }

    /// Apply effects and empty the list.
    pub fn apply(&mut self, effects: &mut Vec<Effect>) {
        for effect in effects.drain(..) {
            match effect {
                Effect::Drive { driver, drive, time } => self.nets.drive(driver, drive, time),
                Effect::SetFrequency { clock, from_edge, hz } => {
                    self.clocks[clock.0 as usize].set_frequency(from_edge, hz);
                    let changed = &self.clocks[clock.0 as usize];
                    // Everything waiting for an edge of this clock now
                    // waits for a different time.
                    for (index, wake) in self.wakes.iter_mut().enumerate() {
                        if let Some(wake) = wake.as_mut().filter(|wake| wake.clock == clock) {
                            self.queue.cancel(wake.event);
                            let event = Event::Wake(DeviceId(index as u32));
                            wake.event = self.queue.schedule(changed.time_of_edge(wake.edge), event);
                        }
                    }
                    for (index, task) in self.tasks.iter_mut().enumerate() {
                        for timer in &mut task.timers {
                            if let Some((_, edge)) = timer.edge.filter(|&(waits_on, _)| waits_on == clock) {
                                self.queue.cancel(timer.event);
                                let event = Event::Task(TaskId(index as u32));
                                timer.event = self.queue.schedule(changed.time_of_edge(edge), event);
                            }
                        }
                    }
                }
            }
        }
    }

    /// Replace the clock edge a device is waiting for.
    pub fn set_wake(&mut self, device: DeviceId, next: Option<(ClockId, u64)>) {
        let slot = &mut self.wakes[device.0 as usize];
        if slot.as_ref().map(|wake| (wake.clock, wake.edge)) == next {
            return;
        }
        if let Some(wake) = slot.take() {
            self.queue.cancel(wake.event);
        }
        if let Some((clock, edge)) = next {
            let time = self.clocks[clock.0 as usize].time_of_edge(edge);
            *slot = Some(PendingWake { clock, edge, event: self.queue.schedule(time, Event::Wake(device)) });
        }
    }

    fn local_time(&self, index: usize) -> Option<Time> {
        self.devices[index].as_ref()?.local_time(&self.clocks)
    }

    /// Run until nothing more can happen, the given time is reached, or a
    /// task asks to stop. A CPU's last instruction may end slightly past
    /// the deadline.
    pub fn run_until(&mut self, deadline: Time) -> Result<Stop, Fault> {
        // For each device that reported being blocked, the epoch at which
        // it did. It cannot do anything until the epoch moves on.
        let mut blocked: Vec<Option<u64>> = vec![None; self.devices.len()];
        self.scope.stop.set(false);
        loop {
            if self.scope.stop.replace(false) {
                self.stop_at(self.now, &blocked)?;
                return Ok(Stop::Requested);
            }

            // The CPU that is furthest behind runs next, up to the time of
            // the one after it.
            let mut pick: Option<(Time, usize)> = None;
            let mut other: Option<Time> = None;
            let mut cpus = false;
            for (index, state) in blocked.iter().enumerate() {
                let Some(time) = self.local_time(index) else { continue };
                cpus = true;
                if *state == Some(self.epoch) {
                    continue;
                }
                let later = match pick {
                    Some((best, _)) if time >= best => time,
                    Some((best, _)) => {
                        pick = Some((time, index));
                        best
                    }
                    None => {
                        pick = Some((time, index));
                        continue;
                    }
                };
                other = Some(other.map_or(later, |other| other.min(later)));
            }

            let Some((time, index)) = pick else {
                // Every CPU is blocked: only an event can change that.
                let next = if self.has_work_now() { Some(self.now) } else { self.queue.next_time() };
                match next {
                    Some(next) if next <= deadline => self.settle(next, None)?,
                    None if cpus => {
                        // Nothing is pending, so this only moves the clock.
                        let end = (0..blocked.len()).filter_map(|index| self.local_time(index)).max();
                        self.settle(end.unwrap_or(self.now), None)?;
                        return Ok(Stop::Halted);
                    }
                    _ => {
                        self.stop_at(deadline, &blocked)?;
                        return Ok(Stop::Deadline);
                    }
                }
                continue;
            };

            if blocked[index].take().is_some() {
                // Something has happened since it blocked. It slept through
                // the time until then.
                let device = self.devices[index].as_mut().expect("device is in its slot");
                device.idle_until(&self.clocks, self.now);
                continue;
            }

            let epoch = self.epoch;
            self.settle(time, None)?;
            if self.epoch != epoch && (self.scope.stop.get() || blocked.iter().any(Option::is_some)) {
                // A task asked to stop, or a blocked CPU may have been
                // woken, and it is behind.
                continue;
            }
            if time >= deadline {
                self.stop_at(deadline, &blocked)?;
                return Ok(Stop::Deadline);
            }

            let limit = deadline.min(self.queue.next_time().unwrap_or(deadline)).min(other.unwrap_or(deadline));
            let mut device = self.devices[index].take().expect("device is in its slot");
            let activity = device.execute(self, DeviceId(index as u32), limit);
            self.devices[index] = Some(device);
            if activity? == Activity::Blocked {
                blocked[index] = Some(self.epoch);
            }
        }
    }

    /// The run ends at `time`: blocked CPUs slept until then.
    fn stop_at(&mut self, time: Time, blocked: &[Option<u64>]) -> Result<(), Fault> {
        self.settle(time, None)?;
        for (index, state) in blocked.iter().enumerate() {
            if state.is_some() {
                let device = self.devices[index].as_mut().expect("device is in its slot");
                device.idle_until(&self.clocks, time);
            }
        }
        Ok(())
    }

    /// Let one active device take a single step. If that leaves it blocked,
    /// it skips ahead to the next event.
    pub fn step(&mut self, device: DeviceId) -> Result<(), Fault> {
        let index = device.0 as usize;
        let local = |sim: &Sim| sim.local_time(index).expect("only active devices can be stepped");
        self.settle(local(self), None)?;
        let mut taken = self.devices[index].take().expect("device is in its slot");
        let activity = taken.step(self, device);
        if let Ok(Activity::Blocked) = activity
            && !self.has_work_now()
            && let Some(event) = self.queue.next_time()
        {
            taken.idle_until(&self.clocks, event);
        }
        self.devices[index] = Some(taken);
        activity?;
        self.settle(local(self), None)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::net::Level;

    type Wake = Option<(ClockId, u64)>;

    /// A device made from a closure that is called on every wake and
    /// returns the edge to wake at next.
    struct Probe<F> {
        wake_at: Wake,
        on_wake: F,
    }

    impl<F: FnMut(Reason, &mut DeviceCx) -> Wake + 'static> Wakeable for Probe<F> {
        fn wake(&mut self, reason: Reason, cx: &mut DeviceCx) {
            self.wake_at = (self.on_wake)(reason, cx);
        }
        fn next_wake(&mut self, _: &[Clock], _: Time) -> Wake {
            self.wake_at
        }
    }

    impl<F: FnMut(Reason, &mut DeviceCx) -> Wake + 'static> Device for Probe<F> {}

    fn probe<F: FnMut(Reason, &mut DeviceCx) -> Wake + 'static>(first: Wake, on_wake: F) -> Probe<F> {
        Probe { wake_at: first, on_wake }
    }

    fn drive(cx: &mut DeviceCx, driver: DriverId, drive: Drive) {
        cx.effects.push(Effect::Drive { driver, drive, time: cx.time });
    }

    #[test]
    fn a_device_is_woken_at_the_edges_it_asks_for() {
        let mut sim = Sim::new();
        let clock = sim.add_clock(1_000_000); // 1 us per edge
        let net = sim.add_net("OUT");
        let driver = sim.add_driver(net);
        let mut high = false;
        sim.add(probe(Some((clock, 5)), move |reason, cx| {
            assert_eq!(reason, Reason::Edge);
            high = !high;
            drive(cx, driver, if high { Drive::High } else { Drive::Low });
            let edge = cx.clock(clock).edge_at_or_after(cx.time);
            (edge < 15).then_some((clock, edge + 5))
        }));

        assert_eq!(sim.run_until(Time::from_us(12)), Ok(Stop::Deadline));
        assert_eq!(sim.now(), Time::from_us(12));
        assert_eq!(sim.nets().level(net), Level::Low);
        assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
        assert_eq!(
            sim.nets().history(net),
            [
                (Time::ZERO, Level::Floating),
                (Time::from_us(5), Level::High),
                (Time::from_us(10), Level::Low),
                (Time::from_us(15), Level::High),
            ]
        );
    }

    #[test]
    fn a_frequency_change_moves_the_wakes_that_wait_on_that_clock() {
        let mut sim = Sim::new();
        let clock = sim.add_clock(1_000_000);
        let other = sim.add_clock(1_000_000);
        let woken = Rc::new(RefCell::new(Vec::new()));

        // Two devices wait for edge 100, one on each clock.
        for (name, waits_on) in [("changed", clock), ("other", other)] {
            let woken = woken.clone();
            sim.add(probe(Some((waits_on, 100)), move |_, cx| {
                woken.borrow_mut().push((name, cx.time));
                None
            }));
        }
        // At edge 10, a third halves the frequency of the first clock.
        sim.add(probe(Some((clock, 10)), move |_, cx| {
            cx.effects.push(Effect::SetFrequency { clock, from_edge: 10, hz: 500_000 });
            None
        }));

        sim.run_until(Time::from_ms(1)).unwrap();
        // 10 edges of 1 us, then 90 of 2 us.
        assert_eq!(*woken.borrow(), [("other", Time::from_us(100)), ("changed", Time::from_us(190))]);
        assert_eq!(sim.clock(clock).hz(), 500_000);
    }

    /// Two devices that each drive their own net high at edge 10, and note
    /// what they see on the other's net then and whenever it changes.
    /// Returns (time, device, woken by an edge, level seen), sorted.
    fn two_observers(order: [usize; 2]) -> Vec<(Time, usize, bool, Level)> {
        let mut sim = Sim::new();
        let clock = sim.add_clock(1_000_000);
        let nets = ["A", "B"].map(|name| sim.add_net(name));
        let drivers = nets.map(|net| sim.add_driver(net));
        let log = Rc::new(RefCell::new(Vec::new()));
        for me in order {
            let (theirs, log) = (nets[1 - me], log.clone());
            let id = sim.add(probe(Some((clock, 10)), move |reason, cx| {
                assert!(matches!(reason, Reason::Edge | Reason::Net(_)));
                let by_edge = reason == Reason::Edge;
                assert!(by_edge || reason == Reason::Net(theirs));
                log.borrow_mut().push((cx.time, me, by_edge, cx.nets.level(theirs)));
                if by_edge {
                    drive(cx, drivers[me], Drive::High);
                }
                None
            }));
            sim.watch(theirs, id.device());
        }
        sim.run_until(Time::from_us(20)).unwrap();
        let mut log = log.borrow().clone();
        log.sort_by_key(|&(time, me, by_edge, _)| (time, !by_edge, me));
        log
    }

    #[test]
    fn devices_woken_at_the_same_instant_do_not_see_each_others_changes() {
        let at = Time::from_us(10);
        // Whichever runs first, both see the other's net floating at the
        // edge. Each is then told of the other's change, at the same
        // instant, and sees it high.
        let expected = [
            (at, 0, true, Level::Floating),
            (at, 1, true, Level::Floating),
            (at, 0, false, Level::High),
            (at, 1, false, Level::High),
        ];
        assert_eq!(two_observers([0, 1]), expected);
        assert_eq!(two_observers([1, 0]), expected);
    }

    #[test]
    fn changes_ripple_through_a_chain_of_devices_within_one_instant() {
        let mut sim = Sim::new();
        let nets = ["A", "B", "C", "D"].map(|name| sim.add_net(name));
        let source = sim.add_driver(nets[0]);
        // Added back to front, so that no order of evaluation could do this
        // in a single pass.
        for stage in (0..3).rev() {
            let (input, output) = (nets[stage], sim.add_driver(nets[stage + 1]));
            let id = sim.add(probe(None, move |_, cx| {
                drive(cx, output, if cx.nets.level(input) == Level::High { Drive::High } else { Drive::Low });
                None
            }));
            sim.watch(input, id.device());
        }
        sim.schedule_drive(source, Drive::High, Time::from_ns(700));
        assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
        assert_eq!(sim.nets().history(nets[3]), [(Time::ZERO, Level::Floating), (Time::from_ns(700), Level::High)]);
    }

    #[test]
    fn a_loop_with_no_delay_in_it_is_a_fault() {
        let mut sim = Sim::new();
        let clock = sim.add_clock(1_000_000);
        let net = sim.add_net("RING");
        let driver = sim.add_driver(net);
        // An inverter with its output wired to its input.
        let id = sim.add(probe(Some((clock, 3)), move |_, cx| {
            drive(cx, driver, if cx.nets.level(net) == Level::High { Drive::Low } else { Drive::High });
            None
        }));
        sim.watch(net, id.device());
        assert_eq!(sim.run_until(Time::from_ms(1)), Err(Fault::Oscillation { time: Time::from_us(3) }));
    }

    #[test]
    fn a_simulation_without_cpus_runs_its_events_up_to_the_deadline() {
        let mut sim = Sim::new();
        let net = sim.add_net("IN");
        let driver = sim.add_driver(net);
        sim.schedule_drive(driver, Drive::High, Time::from_us(3));
        sim.schedule_drive(driver, Drive::Low, Time::from_us(8));
        assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
        assert_eq!((sim.now(), sim.nets().level(net)), (Time::from_us(5), Level::High));
        assert_eq!(sim.run_until(Time::from_us(50)), Ok(Stop::Deadline));
        assert_eq!((sim.now(), sim.nets().level(net)), (Time::from_us(50), Level::Low));
    }

    // ---- tasks ----

    type Log<T> = Rc<RefCell<Vec<T>>>;

    #[test]
    fn a_task_waits_for_times_edges_nets_and_signals() {
        let mut sim = Sim::new();
        let clock = sim.add_clock(1_000_000); // 1 us per edge
        let (input, output) = (sim.add_net("IN"), sim.add_net("OUT"));
        let (stimulus, driver) = (sim.add_driver(input), sim.add_driver(output));
        let signal = sim.signal();
        let log: Log<(&str, Time)> = Rc::default();

        let task = sim.spawn({
            let (signal, log) = (signal.clone(), log.clone());
            |cx| async move {
                let note = |what| log.borrow_mut().push((what, cx.now()));
                note("start");
                cx.delay(Time::from_ns(2500)).await;
                note("delay");
                cx.until_edge(clock, 10).await;
                note("edge 10");
                cx.edges(clock, 5).await;
                note("5 more");
                cx.drive(driver, Drive::High);
                assert_eq!(cx.level(output), Level::Floating, "a task does not see what it has just driven");
                cx.changed(input).await;
                note("net");
                assert_eq!((cx.level(input), cx.level(output)), (Level::Low, Level::High));
                cx.until(Time::from_us(1)).await; // long past: no wait
                signal.wait().await;
                note("signal");
                42
            }
        });
        sim.schedule_drive(stimulus, Drive::Low, Time::from_us(20));

        // Raised before the task waits for it: not remembered.
        signal.raise();
        assert_eq!(sim.run_until(Time::from_us(30)), Ok(Stop::Deadline));
        assert!(!task.is_finished());
        signal.raise();
        assert_eq!(sim.run_until(Time::from_us(40)), Ok(Stop::Deadline));
        assert_eq!(task.take(), Some(42));
        assert_eq!(
            *log.borrow(),
            [
                ("start", Time::ZERO),
                ("delay", Time::from_ns(2500)),
                ("edge 10", Time::from_us(10)),
                ("5 more", Time::from_us(15)),
                ("net", Time::from_us(20)),
                ("signal", Time::from_us(30)),
            ]
        );
        assert_eq!(sim.nets().history(output), [(Time::ZERO, Level::Floating), (Time::from_us(15), Level::High)]);
    }

    /// The same as `two_observers`, written as tasks.
    fn two_observing_tasks(order: [usize; 2]) -> Vec<(Time, usize, Level)> {
        let mut sim = Sim::new();
        let clock = sim.add_clock(1_000_000);
        let nets = ["A", "B"].map(|name| sim.add_net(name));
        let drivers = nets.map(|net| sim.add_driver(net));
        let log: Log<(Time, usize, Level)> = Rc::default();
        for me in order {
            let (theirs, log) = (nets[1 - me], log.clone());
            sim.spawn(move |cx| async move {
                cx.until_edge(clock, 10).await;
                log.borrow_mut().push((cx.now(), me, cx.level(theirs)));
                let changed = cx.changed(theirs);
                cx.drive(drivers[me], Drive::High);
                changed.await;
                log.borrow_mut().push((cx.now(), me, cx.level(theirs)));
            });
        }
        assert_eq!(sim.run_until(Time::from_us(20)), Ok(Stop::Deadline));
        let mut log = log.borrow().clone();
        log.sort_by_key(|&(time, me, level)| (time, level == Level::High, me));
        log
    }

    #[test]
    fn tasks_that_run_at_the_same_instant_do_not_see_each_others_changes() {
        let at = Time::from_us(10);
        let expected =
            [(at, 0, Level::Floating), (at, 1, Level::Floating), (at, 0, Level::High), (at, 1, Level::High)];
        assert_eq!(two_observing_tasks([0, 1]), expected);
        assert_eq!(two_observing_tasks([1, 0]), expected);
    }

    #[test]
    fn a_frequency_change_moves_a_task_that_waits_for_an_edge() {
        let mut sim = Sim::new();
        let clock = sim.add_clock(1_000_000);
        let waiter = sim.spawn(move |cx| async move {
            cx.until_edge(clock, 100).await;
            (cx.now(), cx.edge(clock))
        });
        sim.spawn(move |cx| async move {
            cx.until_edge(clock, 10).await;
            cx.effect(Effect::SetFrequency { clock, from_edge: 10, hz: 500_000 });
            // Counting edges from here uses the new frequency too.
            cx.edges(clock, 1).await;
            assert_eq!(cx.now(), Time::from_us(12));
        });
        sim.run_until(Time::from_us(189)).unwrap();
        assert!(!waiter.is_finished(), "not at 100 us, when the edge would have come before the change");
        sim.run_until(Time::from_ms(1)).unwrap();
        // 10 edges of 1 us, then 90 of 2 us.
        assert_eq!(waiter.take(), Some((Time::from_us(190), 100)));
    }

    #[test]
    fn a_wait_can_be_given_up_after_some_time() {
        let mut sim = Sim::new();
        let net = sim.add_net("IN");
        let stimulus = sim.add_driver(net);
        sim.schedule_drive(stimulus, Drive::High, Time::from_us(30));
        let task = sim.spawn(move |cx| async move {
            let first = cx.within(Time::from_us(10), cx.changed(net)).await;
            let gave_up_at = cx.now();
            let second = cx.within(Time::from_us(50), async {
                cx.changed(net).await;
                cx.level(net)
            });
            (first, gave_up_at, second.await, cx.now())
        });
        sim.run_until(Time::from_ms(1)).unwrap();
        assert_eq!(task.take(), Some((None, Time::from_us(10), Some(Level::High), Time::from_us(30))));
    }

    #[test]
    fn a_task_can_end_the_run() {
        let mut sim = Sim::new();
        let task = sim.spawn(|cx| async move {
            cx.delay(Time::from_us(7)).await;
            cx.stop();
            cx.delay(Time::from_us(7)).await;
        });
        assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Requested));
        assert_eq!(sim.now(), Time::from_us(7));
        assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
        assert!(task.is_finished());
    }

    #[test]
    fn a_device_is_told_when_its_tasks_have_run() {
        let mut sim = Sim::new();
        let told: Log<(Reason, Time, u32)> = Rc::default();
        let shared = Rc::new(std::cell::Cell::new(0));
        sim.add_with(|sim, me| {
            let shared_with_task = shared.clone();
            sim.spawn_for(me, |cx| async move {
                for value in 1..=2 {
                    cx.delay(Time::from_us(5)).await;
                    shared_with_task.set(value);
                }
            });
            let (told, shared) = (told.clone(), shared.clone());
            probe(None, move |reason, cx| {
                told.borrow_mut().push((reason, cx.time, shared.get()));
                None
            })
        });
        sim.run_until(Time::from_ms(1)).unwrap();
        // Once for the task's start, then after each change, at the same
        // instant and with the change already made.
        assert_eq!(
            *told.borrow(),
            [
                (Reason::Tasks, Time::ZERO, 0),
                (Reason::Tasks, Time::from_us(5), 1),
                (Reason::Tasks, Time::from_us(10), 2),
            ]
        );
    }

    #[test]
    #[should_panic(expected = "only be looked at from inside a running task")]
    fn the_simulation_cannot_be_looked_at_from_outside_a_task() {
        Sim::new().cx().now();
    }

    #[test]
    fn a_panic_in_a_task_takes_the_view_back() {
        let mut sim = Sim::new();
        sim.spawn(|_| async { panic!("the task failed") });
        let cx = sim.cx();
        let run = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| sim.run_until(Time::from_us(1))));
        assert!(run.is_err());
        // The view lent to the task is gone again, not left dangling.
        let look = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| cx.now()));
        assert!(look.is_err());
    }
}
