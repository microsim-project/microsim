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
use std::collections::hash_map::Entry;
use std::future::Future;
use std::marker::PhantomData;
use std::pin::Pin;
use std::sync::Arc;
use std::task::Waker;

pub mod air;
mod builder;
mod device;
mod loan;
pub mod net;
mod power;
mod quantity;
mod run;
mod scheduler;
pub mod task;
mod time;

pub use builder::Builder;
pub use device::{Activity, Cpu, Device, DeviceCx, DeviceId, Effect, Id};
use device::{DeviceSlot, DeviceWaker, Held, Waiter};
pub(crate) use device::{Watch, WatchRequest};
#[doc(hidden)]
pub use loan::{LoanMut, Taken};
pub use quantity::{Measured, Quantity};
use run::Batch;
pub(crate) use scheduler::{EventId, Scheduler};
pub use task::{Signal, State, Task, TaskCx, TaskId, first, join};
pub(crate) use task::{States, Woken};
pub use time::{Clock, ClockChange, ParseTimeError, Rate, Time};

use self::air::Air;
use self::net::{
    Contention, Disorder, Drive, DriverId, InputId, NetId, Nets, Overcurrent, Rails, SourceId,
    Unpowered,
};
use self::task::{Request, Scope, WaitId};
use crate::fault::{ComponentFault, Fault, PeripheralFault};
use crate::finding::{Component, ComponentId, Finding, FindingKind};
use crate::map::HashMap;
use crate::param::{Param, Params};
use crate::units::Voltage;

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
    /// The next edge of a clock on a net that something is told the changes of.
    Edge(NetId),
    /// A stimulus scheduled from outside the simulation.
    Drive {
        driver: DriverId,
        drive: Drive,
    },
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
    net_waits: Vec<Vec<(Waiter, Waker)>>,
    /// For each net, by index, the waits for its next change that is not an
    /// edge of a clock.
    wave_waits: Vec<Vec<(Waiter, Waker)>>,
    /// For each net, by index, the devices to poll when what it carries
    /// changes.
    wave_watchers: Vec<Vec<DeviceId>>,
    /// The events for the next edges.
    edges: HashMap<NetId, EventId>,
    /// Which devices watch which nets, and whether [`Sim::watch`] says so
    /// rather than the device alone. A device asks again each time it is
    /// polled, and a net may have thousands of watchers to look through.
    device_watches: HashMap<(NetId, DeviceId), bool>,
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
    /// Each device of a round, with when to poll it next and how many of
    /// `new_watches` came up to its poll.
    next_wakes: Vec<(DeviceId, Option<Time>, usize)>,
    new_watches: Vec<WatchRequest>,
    /// Every finding so far, allowed or not.
    findings: Vec<Finding>,
    allowed: Vec<FindingKind>,
    /// The kinds of finding that are allowed on one net only.
    allowed_on: Vec<(FindingKind, NetId)>,
    /// A finding that was not allowed, to stop the run with.
    disallowed: Option<Finding>,
    /// Each component, by its id.
    components: Vec<Component>,
    /// What every random choice follows from.
    seed: u64,
    /// Which of its datasheet's values a parameter takes, unless a part
    /// says otherwise.
    params: Param,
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

/// What `lists` has for `net`.
fn of_net<T>(lists: &mut Vec<Vec<T>>, net: NetId) -> &mut Vec<T> {
    if lists.len() <= net.index() {
        lists.resize_with(net.index() + 1, Vec::new);
    }
    &mut lists[net.index()]
}

impl Sim {
    /// A simulation with the seed 0.
    pub fn new() -> Self {
        Sim::with_seed(0)
    }

    /// A simulation in which every random choice, such as a parameter's
    /// value between its datasheet's limits, follows from `seed`: the same
    /// seed gives the same run.
    ///
    /// The library does not choose a seed, as that takes a source of
    /// chance, and it does no I/O. A frontend chooses one and reports it,
    /// so that a run can be repeated.
    pub fn with_seed(seed: u64) -> Self {
        Sim {
            nets: Nets::new(),
            queue: Scheduler::new(),
            devices: Vec::new(),
            tasks: Vec::new(),
            scope: Scope::new(),
            watchers: Vec::new(),
            net_waits: Vec::new(),
            wave_waits: Vec::new(),
            wave_watchers: Vec::new(),
            edges: HashMap::default(),
            device_watches: HashMap::default(),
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
            seed,
            params: Param::default(),
        }
    }

    /// What every random choice follows from: see [`Sim::with_seed`].
    pub fn seed(&self) -> u64 {
        self.seed
    }

    /// Which of its datasheet's values a parameter takes, unless its part
    /// says otherwise: [`Param::Random`] unless it was set.
    pub fn params(&self) -> Param {
        self.params
    }

    /// Choose which of its datasheet's values every parameter takes,
    /// unless its part says otherwise. It holds for the components that are
    /// built from now on.
    pub fn params_set(&mut self, params: Param) {
        self.params = params;
    }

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

    /// Record a finding, and stop the run with it unless it is allowed. That a
    /// level is unknown because the simulation cannot solve it says nothing
    /// about the board, so reading one always stops the run.
    fn record(&mut self, finding: Finding) {
        // The same finding again at one instant is one finding, as from a
        // peripheral that starts over after a reset it set off. Whatever
        // else was found in between, as that depends on the order things
        // ran in.
        let instant = self.findings.iter().rev().take_while(|found| found.time == finding.time);
        if instant.into_iter().any(|found| *found == finding) {
            return;
        }
        self.findings.push(finding);
        let allowed = self.allowed.contains(&finding.kind)
            || finding.net.is_some_and(|net| self.allowed_on.contains(&(finding.kind, net)));
        if !allowed || !self.unsolved(&finding).is_empty() {
            self.disallowed.get_or_insert(finding);
        }
    }

    /// The components that keep the level that `finding` is about from being
    /// known, as their elements are not solved.
    fn unsolved(&self, finding: &Finding) -> Vec<ComponentId> {
        match (finding.kind, finding.net) {
            (FindingKind::UnknownInput | FindingKind::NoClock, Some(net)) => {
                self.nets.unsolved(net)
            }
            _ => Vec::new(),
        }
    }

    /// The fault to stop with, if an instant ended with a net shorted, or a
    /// task asked for a fault or reported a finding that is not allowed.
    /// Contentions and overcurrents that instants ended with are recorded as
    /// findings first.
    fn check(&mut self) -> Result<(), Fault> {
        if let Some(Disorder { net, time, last }) = self.nets.disorder_take() {
            return Err(Fault::OutOfOrder { net: self.nets.name(net).to_owned(), time, last });
        }
        if let Some(Unpowered { net, time, component }) = self.nets.unpowered_take() {
            let net = self.nets.name(net).to_owned();
            return Err(self.in_component(component, ComponentFault::NoRails { net, time }));
        }
        while let Some(Contention { net, time, by, component }) = self.nets.contention_take() {
            self.record(Finding::contention(net, time, by).of(component));
        }
        while let Some(Overcurrent { net, time, by, component, .. }) = self.nets.overcurrent_take()
        {
            self.record(Finding::overcurrent(net, time, by).of(component));
        }
        if let Some((net, time)) = self.nets.short_take() {
            let components =
                self.nets.forcing(net).into_iter().map(|id| self.component(id).clone());
            let (net, components) = (self.nets.name(net).to_owned(), components.collect());
            return Err(Fault::ShortCircuit { net, time, components });
        }
        if let Some((fault, component)) = self.scope.fault.take() {
            return Err(self.in_component(component, fault));
        }
        if let Some(finding) = self.disallowed.take() {
            let Finding { kind, net, time, by, component } = finding;
            let net = net.map(|net| self.nets.name(net).to_owned());
            let parts = self.unsolved(&finding);
            if let (Some(net), false) = (&net, parts.is_empty()) {
                let parts = parts.into_iter().map(|part| self.component(part).clone()).collect();
                let fault = ComponentFault::Unsolved { net: net.clone(), time, by, parts };
                return Err(self.in_component(component, fault));
            }
            return Err(
                self.in_component(component, ComponentFault::Finding { kind, net, time, by })
            );
        }
        Ok(())
    }

    /// `fault`, which the model of `component` stopped the run with, named,
    /// with the part of the board that it is over, if it is over one.
    fn in_component(&self, component: ComponentId, fault: ComponentFault) -> Fault {
        let fault = match fault {
            ComponentFault::Peripheral {
                peripheral,
                fault: PeripheralFault::Circuit { part, what },
            } => {
                let part = Box::new(self.component(part).clone());
                ComponentFault::Circuit { peripheral, part, what }
            }
            fault => fault,
        };
        Fault::Component { component: self.component(component).clone(), fault }
    }

    /// `fault`, which `device` stopped the run with, named.
    pub(crate) fn of_device(&self, device: DeviceId, fault: ComponentFault) -> Fault {
        self.in_component(self.devices[device.0 as usize].component, fault)
    }

    /// Add a component of a board for findings to name: its reference
    /// designator, such as "IC7", and its value, such as "74HCT574", if it
    /// has one. See [`Sim::build`].
    pub fn component_add(
        &mut self,
        reference: impl Into<String>,
        value: Option<&str>,
    ) -> ComponentId {
        let reference = reference.into();
        self.components.push(Component { reference, value: value.map(str::to_owned) });
        ComponentId(self.components.len() as u32 - 1)
    }

    /// The rails of the drivers that `component` adds, if
    /// [`Sim::rails_set`] gave it any.
    pub fn rails(&self, component: ComponentId) -> Option<Rails> {
        self.nets.rails(component)
    }

    /// Put `component` on `rails`, as connecting its VCC and GND pins to
    /// them does on a board: the drivers it adds from now on connect their
    /// nets to those two. Set them before the component's model is built.
    ///
    /// Nothing has rails unless it is given them. A component without
    /// them that drives a net stops the run with
    /// [`ComponentFault::NoRails`].
    pub fn rails_set(&mut self, component: ComponentId, rails: Rails) {
        self.nets.rails_set(component, rails);
    }

    /// Add two nets to be rails, named `vcc` and `gnd`. Nothing holds
    /// a voltage between them until a source does: see
    /// [`Sim::source_add`].
    pub fn rails_add(&mut self, vcc: impl Into<String>, gnd: impl Into<String>) -> Rails {
        Rails { vcc: self.nets.add(vcc), gnd: self.nets.add(gnd) }
    }

    /// Add two nets to be rails, named `vcc` and `gnd`, and a source that
    /// holds `volts` between them: the power supply of a board.
    pub fn supply_add(
        &mut self,
        vcc: impl Into<String>,
        gnd: impl Into<String>,
        volts: impl Into<Voltage>,
    ) -> Rails {
        let rails = self.rails_add(vcc, gnd);
        self.source_add(rails.vcc, rails.gnd, volts);
        rails
    }

    /// Add a source that holds `positive` at `volts` above `negative`, as a
    /// battery does.
    pub fn source_add(
        &mut self,
        positive: NetId,
        negative: NetId,
        volts: impl Into<Voltage>,
    ) -> SourceId {
        let volts = volts.into();
        let source = self.nets.source_add(positive, negative, volts);
        // Every input reads again, as when the voltage changes.
        self.source_set(source, volts);
        source
    }

    /// Change the voltage that a source holds, from now on.
    pub fn source_set(&mut self, source: SourceId, volts: impl Into<Voltage>) {
        let now = self.now();
        self.nets.source_set(source, volts, now);
    }

    /// Add a comparator that reads `net` against `volts` above `against`,
    /// from now on: for a task to wait on with
    /// [`TaskCx::crossed`](task::TaskCx::crossed). See [`Nets::crossing_add`].
    pub fn crossing_add(
        &mut self,
        net: NetId,
        against: NetId,
        volts: impl Into<Voltage>,
    ) -> InputId {
        let now = self.now();
        self.nets.crossing_add(net, against, volts, now)
    }

    /// The air that the radios of the simulation share.
    pub fn air(&self) -> &Air {
        &self.scope.air
    }

    /// Have a signal lose `loss` dB between the radios of two components,
    /// either way, from now on: how far apart they are, and what is between
    /// them. It is [`air::LOSS`] unless this says otherwise.
    pub fn air_loss_set(&mut self, one: ComponentId, other: ComponentId, loss: i32) {
        self.scope.air.loss_set(one, other, loss);
    }

    /// The voltage of `net` above `against` now, in volts, if there is one
    /// that is known. See [`Nets::voltage`].
    pub fn voltage(&self, net: NetId, against: NetId) -> Option<f64> {
        self.nets.voltage(net, against)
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
    pub(crate) fn value_set(&mut self, component: ComponentId, value: String) {
        self.components[component.0 as usize].value = Some(value);
    }

    /// Build the model of `component`: what the [`Builder`] makes belongs
    /// to it, and its findings name it.
    pub fn build(&mut self, component: ComponentId) -> Builder<'_> {
        Builder { sim: self, component, chosen: Params::default() }
    }

    /// Add a component, as [`Sim::component_add`] does, and build its
    /// model, as [`Sim::build`] does.
    pub fn component_build(
        &mut self,
        reference: impl Into<String>,
        value: Option<&str>,
    ) -> Builder<'_> {
        let component = self.component_add(reference, value);
        self.build(component)
    }

    /// Add a device built in `component`.
    fn device_add<T: Device>(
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

    pub fn net_add(&mut self, name: impl Into<String>) -> NetId {
        self.nets.add(name)
    }

    /// Poll `device` whenever `net` changes.
    pub fn watch(&mut self, net: NetId, device: DeviceId) {
        self.watch_changes(net, device);
        self.device_watches.insert((net, device), true);
    }

    /// Poll `device` whenever `net` changes, until it no longer asks for that.
    fn watch_changes(&mut self, net: NetId, device: DeviceId) {
        self.nets.watch(net);
        if let Entry::Vacant(watch) = self.device_watches.entry((net, device)) {
            watch.insert(false);
            of_net(&mut self.watchers, net).push(device);
        }
        self.edge_await(net);
    }

    /// Arrange what `device` asked for.
    fn watch_for(&mut self, request: WatchRequest, device: DeviceId) {
        match request {
            WatchRequest::Stop(net) => {
                if let Entry::Occupied(watch) = self.device_watches.entry((net, device))
                    && !watch.get()
                {
                    watch.remove();
                    // The others are polled in the order they were in.
                    self.watchers[net.index()].retain(|&watcher| watcher != device);
                }
            }
            WatchRequest::Start(Watch::Changes(net)) => self.watch_changes(net, device),
            WatchRequest::Start(Watch::Wave(net)) => {
                self.nets.watch(net);
                push_unique(of_net(&mut self.wave_watchers, net), device);
            }
            WatchRequest::Wait(peripheral, number, on, waker) => {
                self.wait_add(Waiter::Peripheral(device, peripheral, number), on, waker);
            }
            WatchRequest::Cancel(peripheral, number, on) => {
                self.wait_cancel(Waiter::Peripheral(device, peripheral, number), on);
            }
            WatchRequest::CancelAll(peripheral) => {
                // Each net is looked at, as a reset is rare. A list of the nets
                // that a chip waits for would cost something at every wait.
                let is_gone = |(waiter, _): &(Waiter, Waker)| waiter.is_of(device, peripheral);
                for waits in self.net_waits.iter_mut().chain(&mut self.wave_waits) {
                    if waits.iter().any(is_gone) {
                        waits.retain(|wait| !is_gone(wait));
                    }
                }
            }
        }
    }

    /// Schedule the next edge of a clock on `net`, if it carries one and
    /// something is told its changes.
    fn edge_await(&mut self, net: NetId) {
        let Some(edge) = self.nets.next_edge(net) else { return };
        let index = net.index();
        let told = self.watchers.get(index).is_some_and(|devices| !devices.is_empty())
            || self.net_waits.get(index).is_some_and(|waits| !waits.is_empty());
        if told && !self.edges.contains_key(&net) {
            self.edges.insert(net, self.queue.schedule(edge, Event::Edge(net)));
        }
    }

    /// Wake what is told the changes of `net`, which had one at the instant
    /// being processed: its next wave, or with `edge`, an edge of a clock. The
    /// devices are added to `batch`.
    fn tell(&mut self, net: NetId, edge: bool, batch: &mut Batch) {
        // Most boards have no clocks on nets, so these are empty. Looking
        // anyway would hash the net on each of its changes.
        if !self.edges.is_empty()
            && let Some(event) = self.edges.remove(&net)
            && !edge
        {
            self.queue.cancel(event);
        }
        if !edge {
            if let Some(waits) = self.wave_waits.get_mut(net.index()) {
                waits.drain(..).for_each(|(_, waker)| waker.wake());
            }
            for &device in self.wave_watchers.get(net.index()).into_iter().flatten() {
                batch.device_add(device);
            }
        }
        for &device in self.watchers.get(net.index()).into_iter().flatten() {
            batch.device_add(device);
        }
        if let Some(waits) = self.net_waits.get_mut(net.index()) {
            waits.drain(..).for_each(|(_, waker)| waker.wake());
        }
        self.edge_await(net);
    }

    /// Wake `waker` the next time that what `on` says happens.
    fn wait_add(&mut self, waiter: Waiter, on: Watch, waker: Waker) {
        let (Watch::Changes(net) | Watch::Wave(net)) = on;
        self.nets.watch(net);
        of_net(self.waits_for(on), net).push((waiter, waker));
        if let Watch::Changes(net) = on {
            self.edge_await(net);
        }
    }

    /// Forget a wait, if what it was for has not come.
    fn wait_cancel(&mut self, waiter: Waiter, on: Watch) {
        let (Watch::Changes(net) | Watch::Wave(net)) = on;
        let Some(waits) = self.waits_for(on).get_mut(net.index()) else { return };
        // Even with hundreds of waits for one net, looking at each costs less
        // than keeping them in order for a binary search.
        if let Some(index) = waits.iter().position(|&(waiting, _)| waiting == waiter) {
            waits.swap_remove(index);
        }
    }

    /// The waits of the kind that `on` is, for each net.
    fn waits_for(&mut self, on: Watch) -> &mut Vec<Vec<(Waiter, Waker)>> {
        match on {
            Watch::Changes(_) => &mut self.net_waits,
            Watch::Wave(_) => &mut self.wave_waits,
        }
    }

    /// Arrange what a wait asked for.
    fn arrange(&mut self, request: Request) {
        match request {
            Request::Time(id, time, waker) => {
                self.queue.schedule(time, Event::Wake(id, waker));
            }
            Request::Net(id, net, waker) => {
                self.wait_add(Waiter::Task(id), Watch::Changes(net), waker);
            }
            Request::Wave(id, net, waker) => {
                self.wait_add(Waiter::Task(id), Watch::Wave(net), waker);
            }
            Request::CancelTime(id, time) => {
                let is_it = |event: &Event| matches!(event, Event::Wake(wait, _) if *wait == id);
                self.queue.cancel_at(time, is_it);
            }
            Request::CancelNet(id, net) => {
                self.wait_cancel(Waiter::Task(id), Watch::Changes(net));
            }
            Request::CancelWave(id, net) => {
                self.wait_cancel(Waiter::Task(id), Watch::Wave(net));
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
    pub fn result_take<T: 'static>(&mut self, task: &Task<T>) -> Option<T> {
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

    /// A CPU, whatever its type.
    ///
    /// # Panics
    ///
    /// If the device was not added with [`Builder::cpu_add`], and so does
    /// not run as a CPU.
    pub fn cpu(&self, id: Id<dyn Cpu>) -> &dyn Cpu {
        self.devices[id.device.0 as usize]
            .device
            .as_ref()
            .expect("device is built")
            .cpu()
            .expect("device was added as a CPU")
    }

    /// Change a driver now.
    pub fn drive(&mut self, driver: DriverId, drive: Drive) {
        self.nets.drive(driver, drive, self.now);
    }

    /// Change a driver at a future time. This is how a test puts a waveform
    /// on a net with exact timing.
    pub fn driver_schedule(&mut self, driver: DriverId, drive: Drive, time: Time) {
        assert!(time >= self.now, "cannot schedule a change in the past");
        self.queue.schedule(time, Event::Drive { driver, drive });
    }
}

#[cfg(test)]
mod tests;
