//! The simulation: it owns the timeline, the nets, the devices on the
//! board and the tasks.
//!
//! # How things run
//!
//! Behaviour is written as tasks (see [`task`]) or as devices that
//! are polled ([`Device`]). Neither changes shared state directly. When one
//! runs it gets a read-only view of the nets, and what it wants changed
//! becomes a list of [`Effect`]s. The root runs everything that has
//! something to do at an instant, and only then applies what was asked
//! for. Two things that run at the same instant therefore cannot see each
//! other's changes, and the order in which they run does not matter.
//!
//! Applying effects can change a net that something else waits on. That is
//! then run at the same instant, and so on until nothing is left to do:
//! only then does time move on. Each such round is what VHDL calls a delta
//! cycle.
//!
//! A stimulus scheduled from outside for some instant is applied before
//! anything runs at that instant, so everything sees it.
//!
//! # Time and clocks
//!
//! The root knows only time. A clock belongs to the chip it is part of,
//! which turns "wake me at clock edge n" into a time, and into another
//! time when its clock changes frequency. A clock that several chips share
//! would be a device of its own that drives a net.
//!
//! # CPUs
//!
//! A device that executes code is "active", a [`Cpu`]: it has its own
//! position on the timeline, and executes on its own until it reaches
//! outside itself, such as with a bus access. That has to see the world as
//! it is at that moment, so the CPU waits ([`Activity::Waiting`]). Once
//! everything up to then has happened, the root resumes it
//! ([`Cpu::resume`]) in a round of its own, in which it makes the access
//! and carries on.
//!
//! With more than one CPU, the one that is furthest behind runs next, up to
//! the time of the next one. Its last instruction may overshoot that by a
//! few cycles, but what it does outside itself waits in line at its own
//! time, so no other CPU sees it early.

use std::any::Any;
use std::collections::{BTreeSet, HashSet};
use std::future::Future;
use std::marker::PhantomData;
use std::ops::{Deref, DerefMut};
use std::pin::Pin;
use std::sync::Arc;
use std::task::{Context, Poll, Wake, Waker};

mod loan;
pub mod net;
mod quantity;
mod scheduler;
pub mod task;
mod time;

pub use loan::{Loan, LoanMut, Taken};
pub use quantity::Quantity;
pub use scheduler::{EventId, Scheduler};
pub use task::{Signal, State, Task, TaskCx, TaskId, Woken, first, join};
pub use time::{Clock, ParseTimeError, Time};

use self::net::{Contention, Drive, DriverId, NetId, Nets};
use self::task::{Request, Scope, WaitId};
use crate::fault::{ComponentFault, Fault};
use crate::finding::{Component, ComponentId, Finding, FindingKind};

/// Rounds at one instant before the simulation is declared stuck.
const MAX_DELTA_CYCLES: u32 = 10_000;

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
    Drive {
        driver: DriverId,
        drive: Drive,
        time: Time,
    },
    /// Something probably wrong was noticed. See [`crate::finding`]. The
    /// simulation names the component of whoever asked.
    Finding(Finding<()>),
}

/// What a device may look at when it is polled, and where it puts what it
/// wants.
pub struct DeviceCx<'a> {
    /// The instant being processed.
    pub time: Time,
    pub nets: &'a Nets,
    pub effects: &'a mut Vec<Effect>,
    wake: Option<Time>,
    watch: &'a mut Vec<NetId>,
    waker: &'a Waker,
}

impl DeviceCx<'_> {
    /// The device's waker: waking it has the simulation poll the device at
    /// the instant it is processing, the next time it looks for work. For a
    /// device that runs futures of its own, as a chip does for its
    /// peripherals. It may be kept, and used from anywhere.
    pub fn waker(&self) -> &Waker {
        self.waker
    }

    /// Change a driver at this instant.
    pub fn drive(&mut self, driver: DriverId, drive: Drive) {
        self.effects.push(Effect::Drive { driver, drive, time: self.time });
    }

    /// Report something probably wrong. The simulation names the
    /// component the device was built in.
    pub fn report(&mut self, finding: Finding<()>) {
        self.effects.push(Effect::Finding(finding));
    }

    /// Ask to be polled again at `time`. Each poll starts afresh: without
    /// this, the device is next polled when a net it watches changes.
    pub fn wake_at(&mut self, time: Time) {
        self.wake = Some(self.wake.map_or(time, |earlier| earlier.min(time)));
    }

    /// Ask to be polled whenever `net` changes, from now on.
    pub fn watch(&mut self, net: NetId) {
        self.watch.push(net);
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Activity {
    Running,
    /// Nothing to execute until an event arrives: asleep, in a loop that
    /// jumps to itself, or in an instruction that waits for a peripheral
    /// to answer. Poll the device at `wake`, if it is given, or when a net
    /// it watches changes.
    Blocked {
        wake: Option<Time>,
    },
    /// The instruction being executed waits for an access to a peripheral,
    /// due at this time. Once everything up to then has happened,
    /// [`Cpu::resume`] performs it and carries on.
    Waiting(Time),
}

/// Something in the simulation that acts on its own: a chip, or a model of
/// something on the board.
///
/// A device is `Send`, so that a chip, and the state it was in, can move
/// to another thread: to run simulations side by side, or to start many
/// from one snapshot.
pub trait Device: Any + Send {
    /// Something the device waits for may have happened: the time it asked
    /// for has come, or a net it watches has changed. Being polled without
    /// either is harmless.
    fn poll(&mut self, cx: &mut DeviceCx);
}

/// An active device, such as a CPU: it runs on a timeline of its own,
/// which the simulation keeps in step with everything else. Added with
/// [`Builder::add_cpu`].
pub trait Cpu: Device {
    /// Where it is on the timeline.
    fn local_time(&self) -> Time;

    /// Execute one step: an instruction or an interrupt entry.
    fn step(&mut self) -> Result<Activity, ComponentFault>;

    /// Execute until `limit`, or until blocked, or until it waits for
    /// something outside it.
    fn execute(&mut self, limit: Time) -> Result<Activity, ComponentFault>;

    /// Perform the access it waits for, at `cx.time`, and carry on with the
    /// instruction that waits for it. Like a poll, it puts what it changes
    /// into `cx`. Called only after it reported [`Activity::Waiting`].
    fn resume(&mut self, cx: &mut DeviceCx) -> Result<Activity, ComponentFault>;

    /// Let time pass while blocked, to at least `until`. Called before it
    /// executes again after it reported being blocked.
    fn idle_until(&mut self, until: Time);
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

enum Event {
    Poll(DeviceId),
    /// A wait for this time, and the waker it left.
    Wake(WaitId, Waker),
    /// A stimulus scheduled from outside the simulation.
    Drive {
        driver: DriverId,
        drive: Drive,
    },
}

/// A device as the simulation holds it, which says whether it is a CPU.
enum Held {
    Passive(Box<dyn Device>),
    Cpu(Box<dyn Cpu>),
}

impl Held {
    fn device(&self) -> &dyn Device {
        match self {
            Held::Passive(device) => &**device,
            Held::Cpu(cpu) => &**cpu,
        }
    }

    fn device_mut(&mut self) -> &mut dyn Device {
        match self {
            Held::Passive(device) => &mut **device,
            Held::Cpu(cpu) => &mut **cpu,
        }
    }

    fn cpu(&self) -> Option<&dyn Cpu> {
        match self {
            Held::Passive(_) => None,
            Held::Cpu(cpu) => Some(&**cpu),
        }
    }

    fn cpu_mut(&mut self) -> Option<&mut dyn Cpu> {
        match self {
            Held::Passive(_) => None,
            Held::Cpu(cpu) => Some(&mut **cpu),
        }
    }
}

/// What the simulation keeps of one device.
struct DeviceSlot {
    /// `None` while the device is being built.
    device: Option<Held>,
    /// The time it asked to be polled at and the event that will do it.
    wake: Option<(Time, EventId)>,
    /// What it is polled with.
    waker: Waker,
    /// The component it was built in, which its findings name.
    component: ComponentId,
    /// Whether it is a CPU that reported being blocked during the current
    /// run. It stays blocked until it is polled: only then can it have
    /// something new to do.
    blocked: bool,
    /// Whether it is a CPU whose instruction waits for an access. A run
    /// does not end while one does.
    waiting: bool,
}

type TaskFuture = Pin<Box<dyn Future<Output = Box<dyn Any + Send>> + Send>>;

struct TaskSlot {
    /// `None` once the task has finished.
    future: Option<TaskFuture>,
    /// What the task returned, until it is taken.
    result: Option<Box<dyn Any + Send>>,
    /// What the task is polled with.
    waker: Waker,
    /// The component it was built in.
    component: ComponentId,
}

/// A device's waker. See [`DeviceCx::waker`].
struct DeviceWaker {
    device: DeviceId,
    woken: Arc<Woken<DeviceId>>,
}

impl Wake for DeviceWaker {
    fn wake(self: Arc<Self>) {
        self.wake_by_ref();
    }

    fn wake_by_ref(self: &Arc<Self>) {
        self.woken.add(self.device);
    }
}

/// What runs in one round.
#[derive(Default)]
struct Batch {
    devices: Vec<DeviceId>,
    tasks: Vec<TaskId>,
    /// By index: whether a device, or a task, is in the batch. Thousands
    /// of devices may watch one net.
    has_device: Vec<bool>,
    has_task: Vec<bool>,
}

impl Batch {
    fn add_device(&mut self, device: DeviceId) {
        if !mark(&mut self.has_device, device.0 as usize) {
            self.devices.push(device);
        }
    }

    fn add_task(&mut self, task: TaskId) {
        if !mark(&mut self.has_task, task.0 as usize) {
            self.tasks.push(task);
        }
    }

    fn clear(&mut self) {
        for device in self.devices.drain(..) {
            self.has_device[device.0 as usize] = false;
        }
        for task in self.tasks.drain(..) {
            self.has_task[task.0 as usize] = false;
        }
    }
}

/// Set a mark, growing the list as needed. Whether it was set already.
fn mark(marks: &mut Vec<bool>, index: usize) -> bool {
    if marks.len() <= index {
        marks.resize(index + 1, false);
    }
    std::mem::replace(&mut marks[index], true)
}

/// Move the findings among `effects` from `start` on to `found`, named
/// after `component`, the one of the device that made them. The other
/// effects keep their order.
fn take_findings(
    effects: &mut Vec<Effect>,
    start: usize,
    component: ComponentId,
    found: &mut Vec<Finding>,
) {
    let mut kept = start;
    for index in start..effects.len() {
        if let Effect::Finding(finding) = effects[index] {
            found.push(finding.of(component));
        } else {
            effects.swap(kept, index);
            kept += 1;
        }
    }
    effects.truncate(kept);
}

pub struct Sim {
    nets: Nets,
    queue: Scheduler<Event>,
    devices: Vec<DeviceSlot>,
    tasks: Vec<TaskSlot>,
    scope: Scope,
    /// For each net, by index, the devices that are polled when it
    /// changes.
    watchers: Vec<Vec<DeviceId>>,
    /// For each net, by index, the waits for its next change.
    net_waits: Vec<Vec<(WaitId, Waker)>>,
    /// Which devices watch which nets. A device asks again each time it is
    /// polled, and a net may have thousands of watchers to look through.
    device_watches: HashSet<(NetId, DeviceId)>,
    /// Devices to poll at the current instant without an event: new ones.
    ready: Vec<DeviceId>,
    /// Devices whose waker was woken, to poll at the current instant.
    woken: Arc<Woken<DeviceId>>,
    /// The time up to which everything has been processed.
    now: Time,
    /// CPUs that were blocked and have been polled since, so that the run
    /// takes them up again.
    unblocked: Vec<DeviceId>,
    /// Kept between uses to avoid allocating.
    scratch: Vec<Effect>,
    /// The findings of a round, named. Kept between uses to avoid
    /// allocating.
    found: Vec<Finding>,
    batch: Batch,
    next_wakes: Vec<(DeviceId, Option<Time>)>,
    new_watches: Vec<NetId>,
    /// Every finding so far, allowed or not.
    findings: Vec<Finding>,
    allowed: Vec<FindingKind>,
    /// The kinds of finding that are allowed on one net only.
    allowed_on: Vec<(FindingKind, NetId)>,
    /// A finding that was not allowed, to stop the run with.
    disallowed: Option<Finding>,
    /// Each component, by its id.
    components: Vec<Component>,
}

/// Builds the model of one component in a [`Sim`]: its devices, tasks and
/// outputs.
///
/// Everything it makes belongs to the component, and the findings of
/// everything it makes name it. Made with [`Sim::build`]. What does not
/// build, such as adding a net or reading the time, goes through to the
/// [`Sim`].
pub struct Builder<'a> {
    sim: &'a mut Sim,
    component: ComponentId,
}

impl Builder<'_> {
    /// The component it builds.
    pub fn component(&self) -> ComponentId {
        self.component
    }

    /// Add a device. It is polled for the first time at the current
    /// instant, the next time the simulation runs.
    pub fn add<T: Device>(&mut self, device: T) -> Id<T> {
        self.add_with(|_, _| device)
    }

    /// Add a device that needs the builder, or its own id, to be built.
    pub fn add_with<T: Device>(
        &mut self,
        build: impl FnOnce(&mut Builder, DeviceId) -> T,
    ) -> Id<T> {
        let component = self.component;
        let build = |sim: &mut Sim, id| build(&mut Builder { sim, component }, id);
        self.sim.add_device(component, build, |device| Held::Passive(Box::new(device)))
    }

    /// Add a CPU: a device that runs on a timeline of its own. It is polled
    /// as any device is, and runs when the simulation does.
    pub fn add_cpu<T: Cpu>(&mut self, cpu: T) -> Id<T> {
        self.sim.add_device(self.component, |_, _| cpu, |cpu| Held::Cpu(Box::new(cpu)))
    }

    /// Add a driver of `net`.
    pub fn add_driver(&mut self, net: NetId) -> DriverId {
        self.sim.nets.add_driver(net, self.component)
    }

    /// Mark a driver as a push-pull output, named `by`: while it drives its
    /// net, another driver that drives the net too is a
    /// [`Contention`](FindingKind::Contention) finding. See
    /// [`Nets::push_pull`](net::Nets::push_pull).
    pub fn push_pull(&mut self, driver: DriverId, by: &'static str) {
        self.sim.nets.push_pull(driver, by);
    }

    /// Start a task. It first runs at the current instant, the next time
    /// the simulation runs.
    pub fn spawn<T, F>(&mut self, task: impl FnOnce(TaskCx) -> F) -> Task<T>
    where
        T: Send + 'static,
        F: Future<Output = T> + Send + 'static,
    {
        self.sim.spawn_in(self.component, task)
    }

    /// A handle to the simulation for code that runs inside tasks. Its
    /// findings and faults name the component.
    pub fn cx(&self) -> TaskCx {
        TaskCx { sim: self.sim.scope.sim, component: self.component }
    }
}

impl Deref for Builder<'_> {
    type Target = Sim;

    fn deref(&self) -> &Sim {
        self.sim
    }
}

impl DerefMut for Builder<'_> {
    fn deref_mut(&mut self) -> &mut Sim {
        self.sim
    }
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
            queue: Scheduler::new(),
            devices: Vec::new(),
            tasks: Vec::new(),
            scope: Scope::new(),
            watchers: Vec::new(),
            net_waits: Vec::new(),
            device_watches: HashSet::new(),
            ready: Vec::new(),
            woken: Arc::default(),
            now: Time::ZERO,
            unblocked: Vec::new(),
            scratch: Vec::new(),
            found: Vec::new(),
            batch: Batch::default(),
            next_wakes: Vec::new(),
            new_watches: Vec::new(),
            findings: Vec::new(),
            allowed: Vec::new(),
            allowed_on: Vec::new(),
            disallowed: None,
            components: Vec::new(),
        }
    }

    // ---- findings ----

    /// Let findings of this kind pass: they are recorded, but no longer
    /// stop the run.
    pub fn allow(&mut self, kind: FindingKind) {
        push_unique(&mut self.allowed, kind);
    }

    /// Let findings of this kind on `net` pass, as [`Sim::allow`] does for
    /// every net: for a net where the board has it so, such as a data line
    /// that floats while its bus is idle.
    pub fn allow_on(&mut self, kind: FindingKind, net: NetId) {
        push_unique(&mut self.allowed_on, (kind, net));
    }

    /// Every finding so far, oldest first, including allowed ones.
    pub fn findings(&self) -> &[Finding] {
        &self.findings
    }

    /// The fault to stop with, if a batch of effects left a net shorted,
    /// or a task asked for a fault or reported a finding that is not allowed.
    /// Contentions that batches left are recorded as findings first.
    fn check(&mut self) -> Result<(), Fault> {
        while let Some(Contention { net, time, by, component }) = self.nets.take_contention() {
            self.record(Finding::contention(net, time, by).of(component));
        }
        if let Some((net, time)) = self.nets.take_short() {
            let components =
                self.nets.forcing(net).into_iter().map(|id| self.component(id).clone());
            let (net, components) = (self.nets.name(net).to_owned(), components.collect());
            return Err(Fault::ShortCircuit { net, time, components });
        }
        if let Some((fault, component)) = self.scope.fault.take() {
            return Err(self.in_component(component, fault));
        }
        if let Some(Finding { kind, net, time, by, component }) = self.disallowed.take() {
            let net = net.map(|net| self.nets.name(net).to_owned());
            return Err(
                self.in_component(component, ComponentFault::Finding { kind, net, time, by })
            );
        }
        Ok(())
    }

    /// `fault`, which the model of `component` stopped the run with, named.
    fn in_component(&self, component: ComponentId, fault: ComponentFault) -> Fault {
        Fault::Component { component: self.component(component).clone(), fault }
    }

    /// `fault`, which `device` stopped the run with, named.
    pub(crate) fn of_device(&self, device: DeviceId, fault: ComponentFault) -> Fault {
        self.in_component(self.devices[device.0 as usize].component, fault)
    }

    // ---- building ----

    /// Add a component of a board for findings to name: its reference
    /// designator, such as "IC7", and its value, such as "74HCT574", if it
    /// has one. See [`Sim::build`].
    pub fn add_component(
        &mut self,
        reference: impl Into<String>,
        value: Option<&str>,
    ) -> ComponentId {
        let reference = reference.into();
        self.components.push(Component { reference, value: value.map(str::to_owned) });
        ComponentId(self.components.len() as u32 - 1)
    }

    /// A component of the simulation.
    pub fn component(&self, component: ComponentId) -> &Component {
        &self.components[component.0 as usize]
    }

    /// The component that `device` was built in.
    pub fn component_of(&self, device: DeviceId) -> ComponentId {
        self.devices[device.0 as usize].component
    }

    /// Give `component` its value, known only once its model is built,
    /// such as a chip's name.
    pub(crate) fn set_value(&mut self, component: ComponentId, value: String) {
        self.components[component.0 as usize].value = Some(value);
    }

    /// Build the model of `component`: what the [`Builder`] makes belongs
    /// to it, and its findings name it.
    pub fn build(&mut self, component: ComponentId) -> Builder<'_> {
        Builder { sim: self, component }
    }

    /// Add a component, as [`Sim::add_component`] does, and build its
    /// model, as [`Sim::build`] does.
    pub fn build_component(
        &mut self,
        reference: impl Into<String>,
        value: Option<&str>,
    ) -> Builder<'_> {
        let component = self.add_component(reference, value);
        self.build(component)
    }

    /// Add a device built in `component`.
    fn add_device<T: Device>(
        &mut self,
        component: ComponentId,
        build: impl FnOnce(&mut Sim, DeviceId) -> T,
        hold: impl FnOnce(T) -> Held,
    ) -> Id<T> {
        let index = self.devices.len();
        let id = DeviceId(index as u32);
        let waker = Waker::from(Arc::new(DeviceWaker { device: id, woken: self.woken.clone() }));
        self.devices.push(DeviceSlot {
            device: None,
            wake: None,
            waker,
            component,
            blocked: false,
            waiting: false,
        });
        let device = build(self, id);
        self.devices[index].device = Some(hold(device));
        self.ready.push(id);
        Id { device: id, marker: PhantomData }
    }

    pub fn add_net(&mut self, name: impl Into<String>) -> NetId {
        self.nets.add(name)
    }

    /// Poll `device` whenever `net` changes.
    pub fn watch(&mut self, net: NetId, device: DeviceId) {
        self.nets.watch(net);
        if self.watchers.len() <= net.index() {
            self.watchers.resize_with(net.index() + 1, Vec::new);
        }
        if self.device_watches.insert((net, device)) {
            self.watchers[net.index()].push(device);
        }
    }

    /// Arrange what a wait asked for.
    fn arrange(&mut self, request: Request) {
        match request {
            Request::Time(id, time, waker) => {
                self.queue.schedule(time, Event::Wake(id, waker));
            }
            Request::Net(id, net, waker) => {
                self.nets.watch(net);
                if self.net_waits.len() <= net.index() {
                    self.net_waits.resize_with(net.index() + 1, Vec::new);
                }
                self.net_waits[net.index()].push((id, waker));
            }
            Request::CancelTime(id, time) => {
                let is_it = |event: &Event| matches!(event, Event::Wake(wait, _) if *wait == id);
                self.queue.cancel_at(time, is_it);
            }
            Request::CancelNet(id, net) => {
                self.net_waits[net.index()].retain(|&(wait, _)| wait != id);
            }
        }
    }

    /// Start a task built in `component`.
    fn spawn_in<T, F>(&mut self, component: ComponentId, task: impl FnOnce(TaskCx) -> F) -> Task<T>
    where
        T: Send + 'static,
        F: Future<Output = T> + Send + 'static,
    {
        let id = TaskId(self.tasks.len() as u32);
        let future = task(TaskCx { sim: self.scope.sim, component });
        let future: TaskFuture =
            Box::pin(async move { Box::new(future.await) as Box<dyn Any + Send> });
        self.tasks.push(TaskSlot {
            future: Some(future),
            result: None,
            waker: self.scope.waker(id),
            component,
        });
        self.scope.woken.add(id);
        Task { id, sim: self.scope.sim, marker: PhantomData }
    }

    fn task_slot<T>(&mut self, task: &Task<T>) -> &mut TaskSlot {
        assert_eq!(
            task.sim, self.scope.sim,
            "a handle can only be used in the simulation it came from"
        );
        &mut self.tasks[task.id.0 as usize]
    }

    /// Whether the task has run to its end and its result is still here.
    pub fn is_finished<T>(&mut self, task: &Task<T>) -> bool {
        self.task_slot(task).result.is_some()
    }

    /// What the task returned, if it has finished. Only the first call
    /// gets it.
    pub fn take_result<T: 'static>(&mut self, task: &Task<T>) -> Option<T> {
        let result = self.task_slot(task).result.take()?;
        Some(*result.downcast().expect("a task's result has the type of its handle"))
    }

    /// A new signal, for telling tasks that something happened.
    pub fn signal(&self) -> Signal {
        self.scope.signal()
    }

    /// Raise a signal from outside the simulation's tasks. See
    /// [`Signal::raise`].
    pub fn raise(&mut self, signal: Signal) {
        self.scope.raise(signal);
    }

    /// New state to share between tasks, and with code outside them.
    pub fn state<R: Send + 'static>(&self, value: R) -> State<R> {
        self.scope.state(value)
    }

    /// Use a state from outside the simulation's tasks.
    pub fn with_state<R: 'static, T>(
        &mut self,
        state: &State<R>,
        use_it: impl FnOnce(&mut R) -> T,
    ) -> T {
        self.scope.use_state(state, use_it)
    }

    // ---- access ----

    pub fn now(&self) -> Time {
        self.now
    }

    pub fn nets(&self) -> &Nets {
        &self.nets
    }

    pub fn nets_mut(&mut self) -> &mut Nets {
        &mut self.nets
    }

    pub fn get<T: Device>(&self, id: Id<T>) -> &T {
        let device: &dyn Any =
            self.devices[id.device.0 as usize].device.as_ref().expect("device is built").device();
        device.downcast_ref().expect("device has the type of its id")
    }

    pub fn get_mut<T: Device>(&mut self, id: Id<T>) -> &mut T {
        let device: &mut dyn Any = self.devices[id.device.0 as usize]
            .device
            .as_mut()
            .expect("device is built")
            .device_mut();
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
        self.nets.has_changes()
            || !self.ready.is_empty()
            || self.scope.woken.any()
            || self.woken.any()
    }

    /// Process everything due at or before `time`, in time order, until
    /// nothing is left to do at each instant.
    ///
    /// At one instant this goes in rounds. Everything with something to do
    /// in a round sees the same state; what it asks for is applied together
    /// at the end of the round. What that sets off runs in the next round,
    /// at the same instant.
    pub fn settle(&mut self, time: Time) -> Result<(), Fault> {
        let mut rounds = 0;
        let mut round_time = self.now;
        let mut batch = std::mem::take(&mut self.batch);
        loop {
            self.check()?;
            batch.clear();
            let round_at;
            if self.has_work_now() {
                round_at = self.now;
                while let Some(net) = self.nets.take_change() {
                    for &device in self.watchers.get(net.index()).into_iter().flatten() {
                        batch.add_device(device);
                    }
                    if let Some(waits) = self.net_waits.get_mut(net.index()) {
                        for (_, waker) in waits.drain(..) {
                            waker.wake();
                        }
                    }
                }
                for device in self.ready.drain(..) {
                    batch.add_device(device);
                }
            } else if let Some(at) = self.queue.next_time().filter(|&at| at <= time) {
                round_at = at;
                self.now = self.now.max(at);
                // Everything else on the queue is later, so this takes
                // exactly the events of this instant.
                let mut stimuli = Vec::new();
                while let Some((_, event)) = self.queue.pop_due(at) {
                    match event {
                        // A stimulus is part of the state that everything
                        // running at this instant sees.
                        Event::Drive { driver, drive } => stimuli.push((driver, drive, at)),
                        Event::Poll(device) => {
                            self.devices[device.0 as usize].wake = None;
                            batch.add_device(device);
                        }
                        Event::Wake(_, waker) => waker.wake(),
                    }
                }
                self.nets.drive_together(stimuli);
            } else {
                break;
            }
            self.woken.drain(|device| batch.add_device(device));
            // The tasks woken for this round, in the order they were
            // spawned.
            self.scope.woken.drain(|task| batch.add_task(task));
            batch.tasks.sort_unstable();
            self.evaluate(&batch, round_at);

            if self.now > round_time {
                round_time = self.now;
                rounds = 0;
            }
            rounds += 1;
            if rounds > MAX_DELTA_CYCLES {
                let components = self.batch_components(&batch);
                return Err(Fault::Oscillation { time: self.now, components });
            }
        }
        self.batch = batch;
        self.now = self.now.max(time);
        Ok(())
    }

    /// The components of the devices and tasks in `batch`, each once, in
    /// the order they were added.
    fn batch_components(&self, batch: &Batch) -> Vec<Component> {
        let devices = batch.devices.iter().map(|device| self.devices[device.0 as usize].component);
        let tasks = batch.tasks.iter().map(|task| self.tasks[task.0 as usize].component);
        let mut ids: Vec<ComponentId> = Vec::new();
        for id in devices.chain(tasks) {
            if !ids.contains(&id) {
                ids.push(id);
            }
        }
        ids.into_iter().map(|id| self.component(id).clone()).collect()
    }

    /// One round: run the given devices and tasks against the state as it
    /// is, then apply everything they asked for.
    fn evaluate(&mut self, batch: &Batch, time: Time) {
        let mut effects = std::mem::take(&mut self.scratch);
        let mut found = std::mem::take(&mut self.found);
        let mut next_wakes = std::mem::take(&mut self.next_wakes);
        let mut new_watches = std::mem::take(&mut self.new_watches);
        let mut device_watches = Vec::new();

        for &device in &batch.devices {
            let slot = &mut self.devices[device.0 as usize];
            let target = slot.device.as_mut().expect("device is built").device_mut();
            let start = effects.len();
            let mut cx = DeviceCx {
                time,
                nets: &self.nets,
                effects: &mut effects,
                wake: None,
                watch: &mut new_watches,
                waker: &slot.waker,
            };
            target.poll(&mut cx);
            next_wakes.push((device, cx.wake));
            take_findings(&mut effects, start, slot.component, &mut found);
            if std::mem::take(&mut slot.blocked) {
                self.unblocked.push(device);
            }
            device_watches.extend(new_watches.drain(..).map(|net| (net, device)));
        }

        if !batch.tasks.is_empty() {
            let (tasks, scope) = (&mut self.tasks, &self.scope);
            scope.time.set(time);
            task::lend(scope, &self.nets, || {
                for &id in &batch.tasks {
                    let task = &mut tasks[id.0 as usize];
                    let Some(future) = task.future.as_mut() else { continue };
                    let poll = future.as_mut().poll(&mut Context::from_waker(&task.waker));
                    if let Poll::Ready(result) = poll {
                        task.future = None;
                        task.result = Some(result);
                    }
                }
            });
        }

        // Whoever now waits for a net must hear of changes made by this
        // very round, so the nets are watched before anything is applied.
        let mut requests = std::mem::take(&mut *self.scope.requests.borrow_mut());
        for (net, device) in device_watches {
            self.watch(net, device);
        }
        for request in requests.drain(..) {
            self.arrange(request);
        }
        *self.scope.requests.borrow_mut() = requests;

        effects.append(&mut self.scope.effects.borrow_mut());
        found.append(&mut self.scope.findings.borrow_mut());
        self.apply(&mut effects, &mut found);
        self.scratch = effects;
        self.found = found;

        for (device, next) in next_wakes.drain(..) {
            self.set_wake(device, next);
        }
        self.next_wakes = next_wakes;
        self.new_watches = new_watches;
    }

    /// Apply effects as one batch and empty the list: a net changes only
    /// if it ends up at a different level, whatever the order of the
    /// effects.
    ///
    /// A short circuit, a fault, or a finding that is not allowed, stops the
    /// run the next time the simulation settles.
    fn apply(&mut self, effects: &mut Vec<Effect>, found: &mut Vec<Finding>) {
        let mut drives = Vec::with_capacity(effects.len());
        for effect in effects.drain(..) {
            match effect {
                Effect::Drive { driver, drive, time } => drives.push((driver, drive, time)),
                Effect::Finding(_) => unreachable!("findings are taken out and named first"),
            }
        }
        for finding in found.drain(..) {
            self.record(finding);
        }
        drives.sort_by_key(|&(_, _, time)| time);
        self.nets.drive_together(drives);
    }

    /// Record a finding, and stop the run with it unless it is allowed.
    fn record(&mut self, finding: Finding) {
        // The same finding again at once is one finding, as from a
        // peripheral that starts over after a reset it set off.
        if self.findings.last() == Some(&finding) {
            return;
        }
        self.findings.push(finding);
        let allowed = self.allowed.contains(&finding.kind)
            || finding.net.is_some_and(|net| self.allowed_on.contains(&(finding.kind, net)));
        if !allowed {
            self.disallowed.get_or_insert(finding);
        }
    }

    /// Replace the time at which a device is next polled.
    fn set_wake(&mut self, device: DeviceId, next: Option<Time>) {
        let wake = &mut self.devices[device.0 as usize].wake;
        if wake.map(|(time, _)| time) == next {
            return;
        }
        if let Some((_, event)) = wake.take() {
            self.queue.cancel(event);
        }
        if let Some(time) = next {
            *wake = Some((time, self.queue.schedule(time, Event::Poll(device))));
        }
    }

    /// Where the device at `index` is on the timeline, if it is a CPU.
    fn local_time(&self, index: usize) -> Option<Time> {
        Some(self.devices[index].device.as_ref()?.cpu()?.local_time())
    }

    /// The CPU at `index`.
    fn cpu_mut(&mut self, index: usize) -> &mut dyn Cpu {
        let held = self.devices[index].device.as_mut().expect("device is built");
        held.cpu_mut().expect("device is a CPU")
    }

    /// Run until nothing more can happen, the given time is reached, or a
    /// task asks to stop. A CPU's last instruction may end slightly past
    /// the deadline.
    pub fn run_until(&mut self, deadline: Time) -> Result<Stop, Fault> {
        // The CPUs that are not blocked, by where they are on the timeline.
        let mut ready = BTreeSet::new();
        for slot in &mut self.devices {
            debug_assert!(!slot.waiting, "a run ended with an instruction waiting");
            slot.blocked = false;
        }
        self.unblocked.clear();
        for index in 0..self.devices.len() {
            if let Some(time) = self.local_time(index) {
                ready.insert((time, index));
            }
        }
        let cpus = !ready.is_empty();
        self.scope.stop.set(false);
        loop {
            if self.scope.stop.replace(false) {
                self.finish_waiting(&mut ready)?;
                self.stop_at(self.now)?;
                return Ok(Stop::Requested);
            }

            // The CPU that is furthest behind runs next, up to the time of
            // the one after it.
            let Some((time, index)) = ready.pop_first() else {
                // Every CPU is blocked: only an event can change that.
                let next =
                    if self.has_work_now() { Some(self.now) } else { self.queue.next_time() };
                match next {
                    Some(next) if next <= deadline => {
                        self.settle(next)?;
                        self.take_up_unblocked(&mut ready);
                    }
                    None if cpus => {
                        // Nothing is pending, so this only moves the clock.
                        let end = (0..self.devices.len())
                            .filter_map(|index| self.local_time(index))
                            .max();
                        self.settle(end.unwrap_or(self.now))?;
                        return Ok(Stop::Halted);
                    }
                    _ => {
                        self.stop_at(deadline)?;
                        return Ok(Stop::Deadline);
                    }
                }
                continue;
            };
            let other = ready.first().map(|&(time, _)| time);

            self.settle(time)?;
            if self.take_up_unblocked(&mut ready) || self.scope.stop.get() {
                // A task asked to stop, or a blocked CPU has been woken,
                // and it is behind.
                ready.insert((time, index));
                continue;
            }
            // An instruction that waits for an access finishes, even past
            // the deadline.
            if std::mem::take(&mut self.devices[index].waiting) {
                let activity = self.resume(DeviceId(index as u32), time)?;
                self.carry_on(index, activity, &mut ready);
                continue;
            }
            if time >= deadline {
                ready.insert((time, index));
                self.finish_waiting(&mut ready)?;
                self.stop_at(deadline)?;
                return Ok(Stop::Deadline);
            }

            let limit = deadline
                .min(self.queue.next_time().unwrap_or(deadline))
                .min(other.unwrap_or(deadline));
            let activity = self
                .cpu_mut(index)
                .execute(limit)
                .map_err(|fault| self.of_device(DeviceId(index as u32), fault))?;
            self.carry_on(index, activity, &mut ready);
            self.take_up_unblocked(&mut ready);
        }
    }

    /// What follows from what a CPU did when it executed or resumed: it
    /// runs on, waits for an access, or is blocked until it is polled.
    fn carry_on(&mut self, index: usize, activity: Activity, ready: &mut BTreeSet<(Time, usize)>) {
        match activity {
            Activity::Running => {
                ready.insert((self.local_time(index).expect("a CPU has a local time"), index));
            }
            Activity::Waiting(at) => {
                self.devices[index].waiting = true;
                ready.insert((at, index));
            }
            Activity::Blocked { wake } => {
                self.devices[index].blocked = true;
                self.set_wake(DeviceId(index as u32), wake);
            }
        }
    }

    /// Before a run ends: let every instruction that waits for the time
    /// of an access finish. One that waits for a peripheral to answer is
    /// blocked instead, and stays in the middle of its instruction.
    fn finish_waiting(&mut self, ready: &mut BTreeSet<(Time, usize)>) -> Result<(), Fault> {
        while let Some(&(time, index)) =
            ready.iter().find(|&&(_, index)| self.devices[index].waiting)
        {
            ready.remove(&(time, index));
            self.devices[index].waiting = false;
            self.settle(time)?;
            let activity = self.resume(DeviceId(index as u32), time)?;
            self.carry_on(index, activity, ready);
        }
        Ok(())
    }

    /// Have a CPU perform the access its instruction waits for, at `time`,
    /// in a round of its own. Everything up to `time` has happened.
    fn resume(&mut self, device: DeviceId, time: Time) -> Result<Activity, Fault> {
        self.round(device, time, |held, cx| {
            held.cpu_mut().expect("a device that waits is a CPU").resume(cx)
        })
        .map_err(|fault| self.of_device(device, fault))
    }

    /// One round at `time` in which only `device` acts: on its own, not
    /// because it was polled. What it asks for is applied at the end, as
    /// for a poll.
    fn round<R>(
        &mut self,
        device: DeviceId,
        time: Time,
        act: impl FnOnce(&mut Held, &mut DeviceCx) -> R,
    ) -> R {
        let mut effects = std::mem::take(&mut self.scratch);
        let mut found = std::mem::take(&mut self.found);
        let mut watch = std::mem::take(&mut self.new_watches);
        let slot = &mut self.devices[device.0 as usize];
        let target = slot.device.as_mut().expect("device is built");
        let mut cx = DeviceCx {
            time,
            nets: &self.nets,
            effects: &mut effects,
            wake: None,
            watch: &mut watch,
            waker: &slot.waker,
        };
        let result = act(target, &mut cx);
        let wake = cx.wake;
        take_findings(&mut effects, 0, slot.component, &mut found);
        for net in watch.drain(..) {
            self.watch(net, device);
        }
        self.apply(&mut effects, &mut found);
        self.scratch = effects;
        self.found = found;
        self.new_watches = watch;
        self.set_wake(device, wake);
        result
    }

    /// A round at `time` in which only the device `id` acts: see
    /// [`Sim::round`]. Everything up to `time` should have happened.
    pub(crate) fn round_of<T: Device, R>(
        &mut self,
        id: Id<T>,
        time: Time,
        act: impl FnOnce(&mut T, &mut DeviceCx) -> R,
    ) -> R {
        self.round(id.device, time, |held, cx| {
            let device: &mut dyn Any = held.device_mut();
            act(device.downcast_mut().expect("device has the type of its id"), cx)
        })
    }

    /// Put the CPUs that were blocked and have been polled since back
    /// among those ready to run. They slept through the time until now.
    /// Whether there were any.
    fn take_up_unblocked(&mut self, ready: &mut BTreeSet<(Time, usize)>) -> bool {
        let any = !self.unblocked.is_empty();
        for device in self.unblocked.drain(..) {
            let index = device.0 as usize;
            let held = self.devices[index].device.as_mut();
            let cpu = held.and_then(Held::cpu_mut).expect("a blocked device is a CPU");
            cpu.idle_until(self.now);
            ready.insert((cpu.local_time(), index));
        }
        any
    }

    /// Run until the given time, even if nothing happens on the way: CPUs
    /// with nothing to do sleep until then. Stops early only if a task asks
    /// to.
    pub fn run_to(&mut self, deadline: Time) -> Result<Stop, Fault> {
        let stop = self.run_until(deadline)?;
        if stop != Stop::Halted {
            return Ok(stop);
        }
        // Everything is blocked and nothing is pending.
        for index in 0..self.devices.len() {
            self.devices[index].blocked = self.local_time(index).is_some();
        }
        self.stop_at(deadline)?;
        Ok(Stop::Deadline)
    }

    /// The run ends at `time`: blocked CPUs slept until then.
    fn stop_at(&mut self, time: Time) -> Result<(), Fault> {
        self.settle(time)?;
        // Those polled on the way there are no longer blocked, but they
        // slept as well.
        for device in self.unblocked.drain(..) {
            self.devices[device.0 as usize].blocked = true;
        }
        for slot in &mut self.devices {
            if std::mem::take(&mut slot.blocked) {
                let cpu = slot.device.as_mut().and_then(Held::cpu_mut);
                cpu.expect("a blocked device is a CPU").idle_until(time);
            }
        }
        Ok(())
    }

    /// Let one active device take a single step. If that leaves it blocked,
    /// it skips ahead to the next event.
    pub fn step(&mut self, device: DeviceId) -> Result<(), Fault> {
        let index = device.0 as usize;
        let local = |sim: &Sim| sim.local_time(index).expect("only active devices can be stepped");
        self.settle(local(self))?;
        let mut activity =
            self.cpu_mut(index).step().map_err(|fault| self.of_device(device, fault))?;
        while let Activity::Waiting(at) = activity {
            self.settle(at)?;
            activity = self.resume(device, at)?;
        }
        if let Activity::Blocked { wake } = activity {
            self.set_wake(device, wake);
            if !self.has_work_now()
                && let Some(event) = self.queue.next_time()
            {
                self.cpu_mut(index).idle_until(event);
            }
        }
        self.settle(local(self))
    }
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};

    use super::*;
    use crate::sim::net::Level;

    /// The bench, as faults name it.
    fn the_bench() -> Component {
        Component { reference: "bench".into(), value: None }
    }

    /// `finding`, made by the bench: the first component of each test.
    fn of_bench(finding: Finding<()>) -> Finding {
        finding.of(ComponentId(0))
    }

    /// A device made from a closure that is called on every poll.
    struct Probe<F>(F);

    impl<F: FnMut(&mut DeviceCx) + Send + 'static> Device for Probe<F> {
        fn poll(&mut self, cx: &mut DeviceCx) {
            (self.0)(cx);
        }
    }

    /// A log that devices and tasks write to: they are `Send`.
    type Log<T> = Arc<Mutex<Vec<T>>>;

    #[test]
    fn a_device_is_polled_at_the_times_it_asks_for() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let net = sim.add_net("OUT");
        let driver = sim.build(bench).add_driver(net);
        // Toggles every 5 us, three times, starting at 5 us.
        let mut toggles = 0;
        sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
            if cx.time > Time::ZERO {
                toggles += 1;
                cx.drive(driver, if toggles % 2 == 1 { Drive::High } else { Drive::Low });
            }
            if toggles < 3 {
                cx.wake_at(cx.time + Time::from_us(5));
                cx.wake_at(cx.time + Time::from_us(50)); // the earlier one counts
            }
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

    /// Two devices hand a net over in one round, polled in either order:
    /// one lets go as the other takes over. The net never changes, so the
    /// device watching it is not woken.
    #[test]
    fn a_handover_in_one_round_does_not_wake_a_watcher() {
        for order in [[0, 1], [1, 0]] {
            let mut sim = Sim::new();
            let bench = sim.add_component("bench", None);
            let net = sim.add_net("BUS");
            let drivers = [sim.build(bench).add_driver(net), sim.build(bench).add_driver(net)];
            sim.drive(drivers[0], Drive::Low);
            for me in order {
                let driver = drivers[me];
                sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
                    if cx.time == Time::ZERO {
                        cx.wake_at(Time::from_us(10));
                    } else {
                        cx.drive(driver, if me == 0 { Drive::HighZ } else { Drive::Low });
                    }
                }));
            }
            let polls: Log<Time> = Log::default();
            let log = polls.clone();
            let watcher = sim
                .build(bench)
                .add(Probe(move |cx: &mut DeviceCx| log.lock().unwrap().push(cx.time)));
            sim.watch(net, watcher.device());
            sim.run_until(Time::from_us(20)).unwrap();
            assert_eq!(*polls.lock().unwrap(), [Time::ZERO], "order {order:?}");
            assert_eq!(sim.nets().history(net), [(Time::ZERO, Level::Low)]);
        }
    }

    #[test]
    fn a_short_circuit_stops_the_run_naming_the_components_of_its_drivers() {
        let mut sim = Sim::new();
        let (u1, bench) =
            (sim.add_component("U1", Some("74HC74")), sim.add_component("bench", None));
        let net = sim.add_net("PA5");
        let (low, high) = (sim.build(u1).add_driver(net), sim.build(bench).add_driver(net));
        sim.drive(low, Drive::Low);
        sim.schedule_drive(high, Drive::High, Time::from_us(3));
        let components =
            vec![Component { reference: "U1".into(), value: Some("74HC74".into()) }, the_bench()];
        assert_eq!(
            sim.run_until(Time::from_us(10)),
            Err(Fault::ShortCircuit { net: "PA5".into(), time: Time::from_us(3), components })
        );
    }

    /// Opposing drivers within one round, resolved by the end of it, are no
    /// short: the order the effects are applied in is not the circuit.
    #[test]
    fn a_conflict_that_a_round_resolves_is_no_short() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let net = sim.add_net("BUS");
        let drivers = [sim.build(bench).add_driver(net), sim.build(bench).add_driver(net)];
        sim.drive(drivers[0], Drive::Low);
        sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
            // Take over driving high while the other lets go.
            cx.drive(drivers[1], Drive::High);
            cx.drive(drivers[0], Drive::HighZ);
        }));
        assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
        assert_eq!(sim.nets().level(net), Level::High);
    }

    /// A contention names the component of the push-pull output, not that
    /// of the other driver, and each driver belongs to the component whose
    /// builder made it.
    #[test]
    fn a_contention_names_the_component_of_the_push_pull_output() {
        let mut sim = Sim::new();
        let (u1, bench) = (sim.add_component("U1", None), sim.add_component("bench", None));
        let net = sim.add_net("BUS");
        let output = sim.build(u1).add_driver(net);
        sim.build(u1).push_pull(output, "Q");
        let other = sim.build(bench).add_driver(net);
        assert_eq!((sim.nets().component_of(output), sim.nets().component_of(other)), (u1, bench));
        sim.drive(output, Drive::High);
        sim.schedule_drive(other, Drive::High, Time::from_us(3));
        sim.allow(FindingKind::Contention);
        assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
        assert_eq!(sim.findings(), [Finding::contention(net, Time::from_us(3), "Q").of(u1)]);
    }

    /// A push-pull output and another driver driving one net at once is a
    /// contention, even when they agree: as soon as they do not, it is a
    /// short.
    #[test]
    fn a_push_pull_output_driving_with_another_is_a_contention() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let net = sim.add_net("BUS");
        let (output, other) = (sim.build(bench).add_driver(net), sim.build(bench).add_driver(net));
        sim.build(bench).push_pull(output, "a buffer");
        sim.drive(output, Drive::High);
        sim.schedule_drive(other, Drive::High, Time::from_us(3));
        let finding = Finding::contention(net, Time::from_us(3), "a buffer");
        assert_eq!(
            sim.run_until(Time::from_us(10)),
            Err(Fault::Component {
                component: the_bench(),
                fault: ComponentFault::Finding {
                    kind: FindingKind::Contention,
                    net: Some("BUS".into()),
                    time: finding.time,
                    by: "a buffer",
                },
            })
        );
        assert_eq!(sim.findings(), [of_bench(finding)]);
    }

    /// Driving to a level nobody knows is driving: it is a contention too,
    /// as is another driver that does.
    #[test]
    fn a_contention_includes_unknown_levels() {
        for (mine, theirs) in [(Drive::Unknown, Drive::Low), (Drive::High, Drive::Unknown)] {
            let mut sim = Sim::new();
            let bench = sim.add_component("bench", None);
            let net = sim.add_net("BUS");
            let (output, other) =
                (sim.build(bench).add_driver(net), sim.build(bench).add_driver(net));
            sim.build(bench).push_pull(output, "a buffer");
            sim.drive(output, mine);
            sim.schedule_drive(other, theirs, Time::from_us(3));
            sim.allow(FindingKind::Contention);
            assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
            let finding = Finding::contention(net, Time::from_us(3), "a buffer");
            assert_eq!(sim.findings(), [of_bench(finding)]);
        }
    }

    /// Pulls, and outputs that let go, are not driving. Nor is a contention
    /// that a round resolves, such as one output taking over as the other
    /// lets go. Open-drain outputs, which are not push-pull, may drive low
    /// together.
    #[test]
    fn pulls_handovers_and_open_drain_outputs_are_no_contention() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let bus = sim.add_net("BUS");
        let (output, other) = (sim.build(bench).add_driver(bus), sim.build(bench).add_driver(bus));
        let pull = sim.build(bench).add_driver(bus);
        sim.build(bench).push_pull(output, "a buffer");
        sim.drive(output, Drive::Low);
        sim.drive(pull, Drive::PullUp);
        sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
            if cx.time == Time::ZERO {
                cx.wake_at(Time::from_us(2));
            } else {
                cx.drive(other, Drive::High);
                cx.drive(output, Drive::HighZ);
            }
        }));
        let sda = sim.add_net("SDA");
        let open_drain = [sim.build(bench).add_driver(sda), sim.build(bench).add_driver(sda)];
        for driver in open_drain {
            sim.drive(driver, Drive::Low);
        }
        assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
        assert_eq!(sim.findings(), []);
    }

    /// A contention is found once, when it starts, and again only after it
    /// has ended.
    #[test]
    fn a_contention_is_found_when_it_starts() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let net = sim.add_net("BUS");
        let (output, other) = (sim.build(bench).add_driver(net), sim.build(bench).add_driver(net));
        sim.build(bench).push_pull(output, "a buffer");
        sim.allow(FindingKind::Contention);
        sim.drive(output, Drive::Low);
        for (us, drive) in
            [(1, Drive::Low), (2, Drive::Unknown), (3, Drive::HighZ), (4, Drive::Low)]
        {
            sim.schedule_drive(other, drive, Time::from_us(us));
        }
        assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
        let found = |us| of_bench(Finding::contention(net, Time::from_us(us), "a buffer"));
        assert_eq!(sim.findings(), [found(1), found(4)]);
    }

    /// A device of the bench's that reports reading a floating input at
    /// 2 us.
    fn reads_floating_input(sim: &mut Sim) -> NetId {
        let net = sim.add_net("BUTTON");
        sim.build_component("bench", None).add(Probe(move |cx: &mut DeviceCx| {
            if cx.time == Time::ZERO {
                cx.wake_at(Time::from_us(2));
            } else {
                cx.report(Finding::floating_input(net, cx.time, "a probe"));
            }
        }));
        net
    }

    #[test]
    fn a_finding_stops_the_run_unless_its_kind_is_allowed() {
        let mut sim = Sim::new();
        reads_floating_input(&mut sim);
        let fault = sim.run_until(Time::from_us(10)).unwrap_err();
        assert_eq!(
            fault,
            Fault::Component {
                component: the_bench(),
                fault: ComponentFault::Finding {
                    kind: FindingKind::FloatingInput,
                    net: Some("BUTTON".into()),
                    time: Time::from_us(2),
                    by: "a probe",
                },
            }
        );
        assert_eq!(
            fault.to_string(),
            "bench: a probe read a floating input on BUTTON at 2 µs \
             (allow FloatingInput findings if intended)"
        );

        let mut sim = Sim::new();
        let net = reads_floating_input(&mut sim);
        sim.allow(FindingKind::FloatingInput);
        assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
        let finding = Finding::floating_input(net, Time::from_us(2), "a probe");
        assert_eq!(sim.findings(), [of_bench(finding)]);
    }

    /// A finding reported twice in a row, as by a peripheral that starts
    /// over and looks again, is recorded once.
    #[test]
    fn the_same_finding_twice_in_a_row_is_recorded_once() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let net = sim.add_net("BUTTON");
        let finding = Finding::floating_input(net, Time::ZERO, "a probe");
        sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
            cx.report(finding);
            cx.report(finding);
        }));
        sim.allow(FindingKind::FloatingInput);
        assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
        assert_eq!(sim.findings(), [of_bench(finding)]);
    }

    #[test]
    fn a_finding_allowed_on_one_net_still_stops_the_run_on_another() {
        let mut sim = Sim::new();
        let net = reads_floating_input(&mut sim);
        sim.allow_on(FindingKind::FloatingInput, net);
        assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
        let finding = Finding::floating_input(net, Time::from_us(2), "a probe");
        assert_eq!(sim.findings(), [of_bench(finding)]);

        let mut sim = Sim::new();
        reads_floating_input(&mut sim);
        let other = sim.add_net("OTHER");
        sim.allow_on(FindingKind::FloatingInput, other);
        assert!(matches!(
            sim.run_until(Time::from_us(10)),
            Err(Fault::Component {
                fault: ComponentFault::Finding { kind: FindingKind::FloatingInput, .. },
                ..
            })
        ));
    }

    #[test]
    fn a_task_that_faults_stops_the_run_with_its_fault() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        sim.build(bench).spawn(|cx| async move {
            cx.delay(Time::from_us(2)).await;
            cx.fault(ComponentFault::Unmodelled { what: "the part's self-test" });
        });
        let fault = sim.run_until(Time::from_us(10)).unwrap_err();
        let fault_in_bench = |fault| Fault::Component { component: the_bench(), fault };
        assert_eq!(
            fault,
            fault_in_bench(ComponentFault::Unmodelled { what: "the part's self-test" })
        );
        assert_eq!(sim.now(), Time::from_us(2));
    }

    /// What a builder makes names its component in its findings: its tasks,
    /// the handles it gives, its push-pull outputs and its devices. What
    /// does not build, such as adding a net, goes through to the simulation.
    #[test]
    fn findings_name_the_component_whose_builder_made_them() {
        let mut sim = Sim::new();
        let u1 = sim.add_component("U1", Some("74HC74"));
        let bench = sim.add_component("bench", None);
        let mut b = sim.build(u1);
        let d = b.add_net("D");
        let bus = b.add_net("BUS");
        b.spawn(move |cx| async move {
            cx.delay(Time::from_us(1)).await;
            cx.report(Finding::floating_input(d, cx.now(), "D"));
        });
        let output = b.add_driver(bus);
        b.push_pull(output, "Q");
        let handle = b.cx();
        let probe = b.add(Probe(move |cx: &mut DeviceCx| {
            if cx.time < Time::from_us(4) {
                cx.wake_at(Time::from_us(4));
            } else {
                cx.report(Finding::busy(cx.time, "a probe"));
            }
        }));
        let mut b = sim.build(bench);
        let other = b.add_driver(bus);
        b.spawn(move |cx| async move {
            cx.delay(Time::from_us(3)).await;
            handle.report(Finding::hold_time(d, cx.now(), "D after CLK"));
        });
        sim.drive(output, Drive::High);
        sim.schedule_drive(other, Drive::High, Time::from_us(2));
        for kind in [
            FindingKind::FloatingInput,
            FindingKind::Contention,
            FindingKind::HoldTime,
            FindingKind::Busy,
        ] {
            sim.allow(kind);
        }
        assert_eq!(sim.run_until(Time::from_us(10)), Ok(Stop::Deadline));
        let named: Vec<_> =
            sim.findings().iter().map(|finding| (finding.by, finding.component)).collect();
        assert_eq!(named, [("D", u1), ("Q", u1), ("D after CLK", u1), ("a probe", u1)]);
        assert_eq!(sim.nets().name(d), "D");
        assert_eq!(sim.component_of(probe.device()), u1);
    }

    /// A fault that a task of a builder stops the run with names the
    /// builder's component.
    #[test]
    fn a_fault_names_the_component_whose_builder_made_its_task() {
        let mut sim = Sim::new();
        let ic3 = sim.add_component("IC3", Some("PCF8574"));
        sim.build(ic3).spawn(|cx| async move {
            cx.delay(Time::from_us(2)).await;
            cx.fault(ComponentFault::Unmodelled { what: "a 10-bit address" });
        });
        assert_eq!(
            sim.run_until(Time::from_us(10)),
            Err(Fault::Component {
                component: Component { reference: "IC3".into(), value: Some("PCF8574".into()) },
                fault: ComponentFault::Unmodelled { what: "a 10-bit address" },
            })
        );
    }

    /// A finding that stops the run gives the name of its component.
    #[test]
    fn a_finding_that_stops_the_run_names_its_component() {
        let mut sim = Sim::new();
        let d = sim.add_net("D");
        sim.build_component("U1", None).spawn(move |cx| async move {
            cx.delay(Time::from_us(2)).await;
            cx.report(Finding::floating_input(d, cx.now(), "D"));
        });
        assert_eq!(
            sim.run_until(Time::from_us(10)),
            Err(Fault::Component {
                component: Component { reference: "U1".into(), value: None },
                fault: ComponentFault::Finding {
                    kind: FindingKind::FloatingInput,
                    net: Some("D".into()),
                    time: Time::from_us(2),
                    by: "D",
                },
            })
        );
    }

    /// Two devices that each drive their own net high at 10 us, and note
    /// what they see on the other's net whenever they are polled after
    /// the start. Returns (time, device, level seen), sorted.
    fn two_observers(order: [usize; 2]) -> Vec<(Time, usize, Level)> {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let nets = ["A", "B"].map(|name| sim.add_net(name));
        let drivers = nets.map(|net| sim.build(bench).add_driver(net));
        let log: Log<(Time, usize, Level)> = Log::default();
        for me in order {
            let (theirs, log) = (nets[1 - me], log.clone());
            let mut driven = false;
            let id = sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
                if cx.time == Time::ZERO {
                    cx.wake_at(Time::from_us(10));
                    return;
                }
                log.lock().unwrap().push((cx.time, me, cx.nets.level(theirs)));
                if !driven {
                    driven = true;
                    cx.drive(drivers[me], Drive::High);
                }
            }));
            sim.watch(theirs, id.device());
        }
        sim.run_until(Time::from_us(20)).unwrap();
        let mut log = log.lock().unwrap().clone();
        log.sort_by_key(|&(time, me, level)| (time, level == Level::High, me));
        log
    }

    /// A CPU that does one thing each time it runs, then sleeps.
    struct Sleeper {
        name: char,
        time: Time,
        log: Log<(char, Time)>,
    }

    impl Device for Sleeper {
        fn poll(&mut self, _: &mut DeviceCx) {}
    }

    impl Cpu for Sleeper {
        fn local_time(&self) -> Time {
            self.time
        }

        fn step(&mut self) -> Result<Activity, ComponentFault> {
            unreachable!("the tests only run a sleeper")
        }

        fn execute(&mut self, _: Time) -> Result<Activity, ComponentFault> {
            self.log.lock().unwrap().push((self.name, self.time));
            self.time += Time::from_us(1);
            Ok(Activity::Blocked { wake: None })
        }

        fn resume(&mut self, _: &mut DeviceCx) -> Result<Activity, ComponentFault> {
            unreachable!("a sleeper does not wait for an access")
        }

        fn idle_until(&mut self, until: Time) {
            self.time = self.time.max(until);
        }
    }

    /// Something happening elsewhere gives a blocked CPU nothing to do, so
    /// it is not run again. Polling it is what wakes it.
    #[test]
    fn a_blocked_cpu_runs_again_only_once_it_is_polled() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let log = Log::default();
        let sleeper = |name, sim: &mut Sim| {
            let net = sim.add_net(format!("WAKE_{name}"));
            let id = sim.build(bench).add_cpu(Sleeper { name, time: Time::ZERO, log: log.clone() });
            sim.watch(net, id.device());
            (id, sim.build(bench).add_driver(net))
        };
        let (a, wake_a) = sleeper('A', &mut sim);
        let (b, _) = sleeper('B', &mut sim);
        sim.schedule_drive(wake_a, Drive::High, Time::from_us(10));

        assert_eq!(sim.run_to(Time::from_us(20)), Ok(Stop::Deadline));
        assert_eq!(
            *log.lock().unwrap(),
            [('A', Time::ZERO), ('B', Time::ZERO), ('A', Time::from_us(10))]
        );
        // Both slept until the end of the run.
        assert_eq!(sim.get(a).time, Time::from_us(20));
        assert_eq!(sim.get(b).time, Time::from_us(20));
    }

    /// A CPU each of whose instructions reaches outside it, at the given
    /// times. It logs the level of `IN` that each access sees.
    struct Accessor {
        name: char,
        time: Time,
        accesses: Vec<Time>,
        input: NetId,
        log: Log<(char, Time, Level)>,
    }

    impl Device for Accessor {
        fn poll(&mut self, _: &mut DeviceCx) {}
    }

    impl Cpu for Accessor {
        fn local_time(&self) -> Time {
            self.time
        }

        fn step(&mut self) -> Result<Activity, ComponentFault> {
            unreachable!("the tests only run an accessor")
        }

        fn execute(&mut self, _: Time) -> Result<Activity, ComponentFault> {
            Ok(match self.accesses.first() {
                Some(&at) => Activity::Waiting(at),
                None => Activity::Blocked { wake: None },
            })
        }

        fn resume(&mut self, cx: &mut DeviceCx) -> Result<Activity, ComponentFault> {
            let at = self.accesses.remove(0);
            assert_eq!(cx.time, at, "an access is resumed at its time");
            self.log.lock().unwrap().push((self.name, at, cx.nets.level(self.input)));
            self.time = at;
            Ok(Activity::Running)
        }

        /// Blocked only once it has made its accesses: its time no longer
        /// matters.
        fn idle_until(&mut self, _: Time) {}
    }

    /// A CPU that waits for an access lets the CPUs behind it run first,
    /// and the access sees everything due by its time.
    #[test]
    fn accesses_of_several_cpus_happen_in_time_order() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let input = sim.add_net("IN");
        let driver = sim.build(bench).add_driver(input);
        sim.schedule_drive(driver, Drive::Low, Time::ZERO);
        sim.schedule_drive(driver, Drive::High, Time::from_us(25));
        let log = Log::default();
        let us = |times: &[u64]| times.iter().map(|&us| Time::from_us(us)).collect();
        for (name, accesses) in [('A', us(&[30])), ('B', us(&[10, 20, 40]))] {
            sim.build(bench).add_cpu(Accessor {
                name,
                time: Time::ZERO,
                accesses,
                input,
                log: log.clone(),
            });
        }

        assert_eq!(sim.run_until(Time::from_us(50)), Ok(Stop::Halted));
        assert_eq!(
            *log.lock().unwrap(),
            [
                ('B', Time::from_us(10), Level::Low),
                ('B', Time::from_us(20), Level::Low),
                ('A', Time::from_us(30), Level::High),
                ('B', Time::from_us(40), Level::High),
            ]
        );
    }

    #[test]
    fn devices_polled_at_the_same_instant_do_not_see_each_others_changes() {
        let at = Time::from_us(10);
        // Whichever runs first, both see the other's net floating. Each is
        // then polled again for the other's change, at the same instant,
        // and sees it high.
        let expected = [
            (at, 0, Level::Floating),
            (at, 1, Level::Floating),
            (at, 0, Level::High),
            (at, 1, Level::High),
        ];
        assert_eq!(two_observers([0, 1]), expected);
        assert_eq!(two_observers([1, 0]), expected);
    }

    #[test]
    fn changes_ripple_through_a_chain_of_devices_within_one_instant() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let nets = ["A", "B", "C", "D"].map(|name| sim.add_net(name));
        let source = sim.build(bench).add_driver(nets[0]);
        // Added back to front, so that no order of evaluation could do this
        // in a single pass. Each asks to watch its input when first polled.
        for stage in (0..3).rev() {
            let (input, output) = (nets[stage], sim.build(bench).add_driver(nets[stage + 1]));
            sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
                cx.watch(input);
                cx.drive(
                    output,
                    if cx.nets.level(input) == Level::High { Drive::High } else { Drive::Low },
                );
            }));
        }
        sim.schedule_drive(source, Drive::High, Time::from_ns(700));
        assert_eq!(sim.run_until(Time::from_us(1)), Ok(Stop::Deadline));
        assert_eq!(
            sim.nets().history(nets[3]),
            [(Time::ZERO, Level::Low), (Time::from_ns(700), Level::High)],
            "low from the start, when every stage copied its floating input as low"
        );
    }

    #[test]
    fn a_loop_with_no_delay_in_it_is_a_fault() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let net = sim.add_net("RING");
        let driver = sim.build(bench).add_driver(net);
        // An inverter with its output wired to its input, switched on at
        // 3 us.
        let id = sim.build(bench).add(Probe(move |cx: &mut DeviceCx| {
            if cx.time == Time::ZERO {
                cx.wake_at(Time::from_us(3));
            } else {
                cx.drive(
                    driver,
                    if cx.nets.level(net) == Level::High { Drive::Low } else { Drive::High },
                );
            }
        }));
        sim.watch(net, id.device());
        assert_eq!(
            sim.run_until(Time::from_ms(1)),
            Err(Fault::Oscillation { time: Time::from_us(3), components: vec![the_bench()] })
        );
    }

    #[test]
    fn a_simulation_without_cpus_runs_its_events_up_to_the_deadline() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let net = sim.add_net("IN");
        let driver = sim.build(bench).add_driver(net);
        sim.schedule_drive(driver, Drive::High, Time::from_us(3));
        sim.schedule_drive(driver, Drive::Low, Time::from_us(8));
        assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
        assert_eq!((sim.now(), sim.nets().level(net)), (Time::from_us(5), Level::High));
        assert_eq!(sim.run_until(Time::from_us(50)), Ok(Stop::Deadline));
        assert_eq!((sim.now(), sim.nets().level(net)), (Time::from_us(50), Level::Low));
    }

    /// A device that keeps its waker and notes when it is polled.
    struct Keeper {
        waker: Arc<Mutex<Option<Waker>>>,
        polls: Log<Time>,
    }

    impl Device for Keeper {
        fn poll(&mut self, cx: &mut DeviceCx) {
            *self.waker.lock().unwrap() = Some(cx.waker().clone());
            self.polls.lock().unwrap().push(cx.time);
        }
    }

    /// A device that runs futures of its own, as a chip does, hands out
    /// its waker. Waking it, from anywhere, has the simulation poll the
    /// device at the instant it is at.
    #[test]
    fn a_device_whose_waker_is_woken_is_polled() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let (waker, polls) = (Arc::default(), Log::default());
        sim.build(bench).add(Keeper { waker: Arc::clone(&waker), polls: polls.clone() });
        assert_eq!(sim.run_until(Time::from_us(3)), Ok(Stop::Deadline));
        assert_eq!(*polls.lock().unwrap(), [Time::ZERO]);
        let waker: Waker = waker.lock().unwrap().take().expect("the device was polled");
        std::thread::spawn(move || waker.wake()).join().unwrap();
        assert_eq!(sim.run_until(Time::from_us(5)), Ok(Stop::Deadline));
        assert_eq!(*polls.lock().unwrap(), [Time::ZERO, Time::from_us(3)]);
    }

    // ---- tasks ----

    #[test]
    fn a_task_waits_for_times_nets_and_signals() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let (input, output) = (sim.add_net("IN"), sim.add_net("OUT"));
        let (stimulus, driver) =
            (sim.build(bench).add_driver(input), sim.build(bench).add_driver(output));
        let signal = sim.signal();
        let log: Log<(&str, Time)> = Log::default();

        let task = sim.build(bench).spawn({
            let log = log.clone();
            move |cx| async move {
                let note = |what| log.lock().unwrap().push((what, cx.now()));
                note("start");
                cx.delay(Time::from_ns(2500)).await;
                note("delay");
                cx.until(Time::from_us(10)).await;
                note("until");
                cx.delay(Time::from_us(5)).await;
                note("5 more");
                cx.drive(driver, Drive::High);
                assert_eq!(
                    cx.level(output),
                    Level::Floating,
                    "a task does not see what it has just driven"
                );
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
        sim.raise(signal);
        assert_eq!(sim.run_until(Time::from_us(30)), Ok(Stop::Deadline));
        assert!(!sim.is_finished(&task));
        sim.raise(signal);
        assert_eq!(sim.run_until(Time::from_us(40)), Ok(Stop::Deadline));
        assert_eq!(sim.take_result(&task), Some(42));
        assert_eq!(
            *log.lock().unwrap(),
            [
                ("start", Time::ZERO),
                ("delay", Time::from_ns(2500)),
                ("until", Time::from_us(10)),
                ("5 more", Time::from_us(15)),
                ("net", Time::from_us(20)),
                ("signal", Time::from_us(30)),
            ]
        );
        assert_eq!(
            sim.nets().history(output),
            [(Time::ZERO, Level::Floating), (Time::from_us(15), Level::High)]
        );
    }

    /// The same as `two_observers`, written as tasks.
    fn two_observing_tasks(order: [usize; 2]) -> Vec<(Time, usize, Level)> {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let nets = ["A", "B"].map(|name| sim.add_net(name));
        let drivers = nets.map(|net| sim.build(bench).add_driver(net));
        let log: Log<(Time, usize, Level)> = Log::default();
        for me in order {
            let (theirs, log) = (nets[1 - me], log.clone());
            sim.build(bench).spawn(move |cx| async move {
                cx.until(Time::from_us(10)).await;
                log.lock().unwrap().push((cx.now(), me, cx.level(theirs)));
                let changed = cx.changed(theirs);
                cx.drive(drivers[me], Drive::High);
                changed.await;
                log.lock().unwrap().push((cx.now(), me, cx.level(theirs)));
            });
        }
        assert_eq!(sim.run_until(Time::from_us(20)), Ok(Stop::Deadline));
        let mut log = log.lock().unwrap().clone();
        log.sort_by_key(|&(time, me, level)| (time, level == Level::High, me));
        log
    }

    #[test]
    fn tasks_that_run_at_the_same_instant_do_not_see_each_others_changes() {
        let at = Time::from_us(10);
        let expected = [
            (at, 0, Level::Floating),
            (at, 1, Level::Floating),
            (at, 0, Level::High),
            (at, 1, Level::High),
        ];
        assert_eq!(two_observing_tasks([0, 1]), expected);
        assert_eq!(two_observing_tasks([1, 0]), expected);
    }

    #[test]
    fn a_wait_can_be_given_up_after_some_time() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let net = sim.add_net("IN");
        let stimulus = sim.build(bench).add_driver(net);
        sim.schedule_drive(stimulus, Drive::High, Time::from_us(30));
        let task = sim.build(bench).spawn(move |cx| async move {
            let first = cx.within(Time::from_us(10), cx.changed(net)).await;
            let gave_up_at = cx.now();
            let second = cx.within(Time::from_us(50), async {
                cx.changed(net).await;
                cx.level(net)
            });
            (first, gave_up_at, second.await, cx.now())
        });
        sim.run_until(Time::from_ms(1)).unwrap();
        assert_eq!(
            sim.take_result(&task),
            Some((None, Time::from_us(10), Some(Level::High), Time::from_us(30)))
        );
    }

    #[test]
    fn a_task_can_end_the_run() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let task = sim.build(bench).spawn(|cx| async move {
            cx.delay(Time::from_us(7)).await;
            cx.stop();
            cx.delay(Time::from_us(7)).await;
        });
        assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Requested));
        assert_eq!(sim.now(), Time::from_us(7));
        assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
        assert!(sim.is_finished(&task));
    }

    #[test]
    #[should_panic(expected = "only be looked at from inside a running task")]
    fn the_simulation_cannot_be_looked_at_from_outside_a_task() {
        Sim::new().build_component("bench", None).cx().now();
    }

    #[test]
    fn a_panic_in_a_task_takes_the_view_back() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        sim.build(bench).spawn(|_| async { panic!("the task failed") });
        let cx = sim.build(bench).cx();
        let run = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            sim.run_until(Time::from_us(1))
        }));
        assert!(run.is_err());
        // The view lent to the task is gone again, not left dangling.
        let look = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| cx.now()));
        assert!(look.is_err());
    }

    #[test]
    fn joined_futures_run_side_by_side() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let task = sim.build(bench).spawn(|cx| async move {
            let slow = async {
                cx.delay(Time::from_us(9)).await;
                ("slow", cx.now())
            };
            let fast = async {
                cx.delay(Time::from_us(4)).await;
                ("fast", cx.now())
            };
            (join(slow, fast).await, cx.now())
        });
        sim.run_until(Time::from_ms(1)).unwrap();
        let at = Time::from_us;
        assert_eq!(sim.take_result(&task), Some(((("slow", at(9)), ("fast", at(4))), at(9))));
    }

    #[test]
    fn the_first_wait_to_finish_wins() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let net = sim.add_net("IN");
        let stimulus = sim.build(bench).add_driver(net);
        sim.schedule_drive(stimulus, Drive::High, Time::from_us(5));
        let task = sim.build(bench).spawn(move |cx| async move {
            let by_net = first([cx.changed(net), cx.delay(Time::from_us(9))]).await;
            let at = cx.now();
            let by_time = first([cx.changed(net), cx.delay(Time::from_us(9))]).await;
            (by_net.0, at, by_time.0, cx.now())
        });
        sim.run_until(Time::from_ms(1)).unwrap();
        assert_eq!(sim.take_result(&task), Some((0, Time::from_us(5), 1, Time::from_us(14))));
    }

    #[test]
    fn stopping_is_not_carried_over_to_the_next_run() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let done = sim.state(false);
        let mut flag = done.clone();
        sim.build(bench).spawn(|cx| async move {
            cx.stop();
            cx.delay(Time::from_us(1)).await;
            flag.with(|done| *done = true);
        });
        assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Requested));
        assert!(!sim.with_state(&done, |done| *done));
        assert_eq!(sim.run_until(Time::from_ms(1)), Ok(Stop::Deadline));
        assert!(sim.with_state(&done, |done| *done));
    }

    #[test]
    fn a_simulation_with_tasks_moves_to_another_thread() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let net = sim.add_net("OUT");
        let driver = sim.build(bench).add_driver(net);
        let signal = sim.signal();
        let task = sim.build(bench).spawn(move |cx| async move {
            signal.wait().await;
            cx.drive(driver, Drive::High);
            cx.now()
        });
        sim.run_until(Time::from_us(1)).unwrap();
        sim.raise(signal);
        let (mut sim, ran) = std::thread::spawn(move || {
            let ran = sim.run_until(Time::from_us(2));
            (sim, ran)
        })
        .join()
        .unwrap();
        assert_eq!(ran, Ok(Stop::Deadline));
        assert_eq!(sim.take_result(&task), Some(Time::from_us(1)));
        assert_eq!(sim.nets().level(net), Level::High);
    }

    #[test]
    fn tasks_share_state_and_wake_each_other() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let (queue, more) = (sim.state(Vec::new()), sim.signal());
        let mut producer = queue.clone();
        sim.build(bench).spawn(move |cx| async move {
            for value in 1..=3 {
                cx.delay(Time::from_us(1)).await;
                producer.with(|queue| queue.push(value));
                more.raise();
            }
        });
        let mut consumer = queue.clone();
        let task = sim.build(bench).spawn(move |cx| async move {
            let mut seen = Vec::new();
            while seen.len() < 3 {
                match consumer.with(Vec::pop) {
                    Some(value) => seen.push((value, cx.now())),
                    None => more.wait().await,
                }
            }
            seen
        });
        sim.run_until(Time::from_us(10)).unwrap();
        let at = Time::from_us;
        assert_eq!(sim.take_result(&task), Some(vec![(1, at(1)), (2, at(2)), (3, at(3))]));
        assert_eq!(sim.with_state(&queue, |queue| queue.len()), 0);
    }

    /// `FuturesUnordered` polls only those of its futures whose own waker
    /// was woken. So each wait has to wake the waker it was polled with:
    /// polling the task as a whole would leave them all pending for ever.
    #[test]
    fn a_future_that_polls_only_what_was_woken_runs_to_its_end() {
        use futures_util::StreamExt;
        use futures_util::stream::FuturesUnordered;

        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let net = sim.add_net("IN");
        let stimulus = sim.build(bench).add_driver(net);
        sim.schedule_drive(stimulus, Drive::High, Time::from_us(2));
        let signal = sim.signal();
        let task = sim.build(bench).spawn(move |cx| async move {
            let mut waits = FuturesUnordered::new();
            let wait = |name, wait: task::Wait| async move {
                wait.await;
                (name, cx.now())
            };
            waits.push(wait("3 us", cx.delay(Time::from_us(3))));
            waits.push(wait("net", cx.changed(net)));
            waits.push(wait("signal", signal.wait()));
            waits.push(wait("1 us", cx.delay(Time::from_us(1))));
            let mut order = Vec::new();
            while let Some(done) = waits.next().await {
                order.push(done);
            }
            order
        });
        sim.build(bench).spawn(move |cx| async move {
            cx.delay(Time::from_us(4)).await;
            signal.raise();
        });
        sim.run_until(Time::from_ms(1)).unwrap();
        let at = Time::from_us;
        assert_eq!(
            sim.take_result(&task),
            Some(vec![("1 us", at(1)), ("net", at(2)), ("3 us", at(3)), ("signal", at(4))])
        );
    }

    /// A wait that loses, in `first` or to the time limit of `within`,
    /// takes its timer and its place among a net's watchers with it. A
    /// timer left behind would keep the simulation from seeing that
    /// nothing is pending.
    #[test]
    fn a_wait_that_is_dropped_leaves_nothing_behind() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let net = sim.add_net("IN");
        let stimulus = sim.build(bench).add_driver(net);
        sim.schedule_drive(stimulus, Drive::High, Time::from_us(5));
        let signal = sim.signal();
        let task = sim.build(bench).spawn(move |cx| async move {
            // The net wins: the timer goes.
            first([cx.changed(net), cx.delay(Time::from_ms(1))]).await;
            // The time limit wins: the waits for the net and the signal go.
            cx.within(Time::from_us(1), first([cx.changed(net), signal.wait()])).await;
            cx.now()
        });
        sim.run_until(Time::from_us(100)).unwrap();
        assert_eq!(sim.take_result(&task), Some(Time::from_us(6)));
        assert_eq!(sim.queue.next_time(), None);
        assert!(sim.net_waits.iter().all(Vec::is_empty));
        // Nobody waits for the signal, so raising it runs nothing.
        sim.raise(signal);
        assert!(!sim.has_work_now());
    }

    /// The order of the wakes does not decide the order of the run.
    #[test]
    fn tasks_woken_for_the_same_instant_run_in_the_order_they_were_spawned() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let signals = [sim.signal(), sim.signal(), sim.signal()];
        let log: Log<usize> = Log::default();
        for (index, signal) in signals.into_iter().enumerate() {
            let log = log.clone();
            sim.build(bench).spawn(move |_| async move {
                signal.wait().await;
                log.lock().unwrap().push(index);
            });
        }
        sim.run_until(Time::from_us(1)).unwrap();
        for index in [2, 0, 1] {
            sim.raise(signals[index]);
        }
        sim.run_until(Time::from_us(2)).unwrap();
        assert_eq!(*log.lock().unwrap(), [0, 1, 2]);
    }

    /// A future of somebody else's keeps the waker and wakes it when it
    /// likes, here from another thread. The task runs at the instant the
    /// simulation is at when it next looks for work.
    #[test]
    fn a_waker_wakes_its_task_from_anywhere() {
        use std::sync::atomic::{AtomicBool, Ordering};
        use std::sync::{Arc, Mutex};
        use std::task::Waker;

        #[derive(Clone, Default)]
        struct Gate {
            open: Arc<AtomicBool>,
            waker: Arc<Mutex<Option<Waker>>>,
        }

        impl Future for Gate {
            type Output = ();

            fn poll(self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<()> {
                *self.waker.lock().unwrap() = Some(context.waker().clone());
                if self.open.load(Ordering::SeqCst) { Poll::Ready(()) } else { Poll::Pending }
            }
        }

        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let gate = Gate::default();
        let task = sim.build(bench).spawn({
            let gate = gate.clone();
            move |cx| async move {
                gate.await;
                cx.now()
            }
        });
        assert_eq!(sim.run_until(Time::from_us(3)), Ok(Stop::Deadline));
        assert!(!sim.is_finished(&task));
        std::thread::spawn(move || {
            gate.open.store(true, Ordering::SeqCst);
            gate.waker.lock().unwrap().take().expect("the task was polled").wake();
        })
        .join()
        .unwrap();
        sim.run_until(Time::from_us(5)).unwrap();
        assert_eq!(sim.take_result(&task), Some(Time::from_us(3)));
    }

    #[test]
    #[should_panic(expected = "a handle can only be used in the simulation it came from")]
    fn a_handle_from_another_simulation_is_refused() {
        let other = Sim::new().signal();
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        sim.build(bench).spawn(move |_| async move { other.raise() });
        let _ = sim.run_until(Time::from_us(1));
    }

    #[test]
    #[should_panic(expected = "a state cannot be used while it is in use")]
    fn a_state_cannot_be_used_inside_its_own_use() {
        let mut sim = Sim::new();
        let bench = sim.add_component("bench", None);
        let state = sim.state(0);
        let (mut outer, inner) = (state.clone(), state);
        sim.build(bench).spawn(move |_| async move { outer.with(|_| inner.get(|value| *value)) });
        let _ = sim.run_until(Time::from_us(1));
    }

    /// Checked at compile time.
    #[expect(dead_code, reason = "the check is made by compiling it, not by calling it")]
    fn the_simulation_and_its_handles_are_send() {
        fn send<T: Send>() {}
        send::<Sim>();
        send::<TaskCx>();
        send::<Signal>();
        send::<State<std::rc::Rc<()>>>();
        send::<Task<std::rc::Rc<()>>>();
    }
}
