//! Behaviour written as `async` code.
//!
//! A task is an `async` function that the simulation runs: a device on the
//! board, or the script of a test. It can wait for a time, for a change of
//! a net, or for a [`Signal`] that other code raises. Between waits it runs
//! without time passing.
//!
//! The peripherals inside a chip are written the same way, but are run by
//! their chip and count its clock: see [`crate::peripheral`].
//!
//! While it runs, a task sees the nets as they were when the
//! current instant's round of work began, exactly like any other device.
//! What it drives is applied when every task and device with something to
//! do in that round has run, so tasks that run at the same instant cannot
//! see each other's changes, and the order they run in does not matter.
//!
//! State that a task shares with other code lives in a [`State`]. The
//! pattern is that of a condition variable: the state holds the facts, a
//! signal only says "something changed", and the task looks at the state
//! again after waking.
//!
//! Every wait can tell by itself whether what it waits for has happened, so
//! waking a task for no reason is harmless, and waits can be combined, as
//! [`TaskCx::within`] does.
//!
//! # Waking
//!
//! A task is polled with a waker of its own, and runs again when that is
//! woken. A wait that is not over yet leaves the waker it was polled with
//! where its event will find it: with the timers, with the watchers of a
//! net, or with the waiters of a signal. It takes it back when it is over
//! or dropped. So futures from elsewhere work too, including those that
//! poll only the parts of them that were woken.
//!
//! Tasks that are woken for the same instant run in the order they were
//! spawned, whatever the order of the wakes.
//!
//! # Handles
//!
//! The simulation owns everything its tasks share: the nets, signals,
//! states and results. A handle such as [`TaskCx`], [`Signal`] or [`State`]
//! is only a number, and the simulation lends what it stands for while it
//! runs a task. Handles and tasks are therefore `Send`, and so is the
//! simulation: it can move to another thread, tasks and all. The price is
//! that a handle only works inside a running task of its own simulation.
//! Outside, the simulation's own methods, such as [`Sim::raise`], do the
//! same work.
//!
//! Tasks are suspended Rust futures, so a simulation with tasks in it
//! cannot be copied or saved. Because a run is deterministic, any state can
//! be reached again by running from the start with the same inputs.
//!
//! [`Sim::raise`]: super::Sim::raise

use std::any::Any;
use std::cell::{Cell, RefCell};
use std::future::Future;
use std::marker::PhantomData;
use std::pin::Pin;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::task::{Context, Poll, Wake, Waker};

use super::air::{Air, AirChange, Carrier};
use super::loan::Loan;
use super::net::{Drive, DriverId, InputId, Level, NetId, Nets, Thresholds};
use super::{Effect, Time};
use crate::ComponentFault;
use crate::finding::{ComponentId, Finding};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct TaskId(pub(super) u32);

/// Tells simulations apart, so that a handle used in the wrong one is
/// caught.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct SimId(u32);

impl SimId {
    pub(super) fn new() -> SimId {
        static NEXT: AtomicU32 = AtomicU32::new(0);
        SimId(NEXT.fetch_add(1, Ordering::Relaxed))
    }
}

/// What has been woken and not run since: tasks, devices, or the
/// peripherals of a chip.
///
/// Wakers hold it, and a waker may be used from any thread, so it is
/// shared and locked.
pub(crate) struct Woken<I> {
    woken: Mutex<Vec<I>>,
    /// Whether there are any. Whoever runs them asks far more often than
    /// anything is woken, and this answers without taking the lock.
    any: AtomicBool,
}

impl<I> Default for Woken<I> {
    fn default() -> Self {
        Woken { woken: Mutex::default(), any: AtomicBool::default() }
    }
}

impl<I> Woken<I> {
    pub fn add(&self, id: I) {
        let mut woken = self.woken.lock().unwrap_or_else(PoisonError::into_inner);
        woken.push(id);
        self.any.store(true, Ordering::Release);
    }

    pub fn any(&self) -> bool {
        self.any.load(Ordering::Acquire)
    }

    /// Hand each one that was woken to `take`, and forget them. One that
    /// was woken twice comes twice.
    pub fn drain(&self, mut take: impl FnMut(I)) {
        if !self.any() {
            return;
        }
        let mut woken = self.woken.lock().unwrap_or_else(PoisonError::into_inner);
        self.any.store(false, Ordering::Release);
        woken.drain(..).for_each(&mut take);
    }
}

/// What a task is polled with. Waking it has the simulation run the task
/// at the instant it is processing, the next time it looks for work.
struct TaskWaker {
    task: TaskId,
    woken: Arc<Woken<TaskId>>,
}

impl Wake for TaskWaker {
    fn wake(self: Arc<Self>) {
        self.wake_by_ref();
    }

    fn wake_by_ref(self: &Arc<Self>) {
        self.woken.add(self.task);
    }
}

/// Tells one wait's place among the timers or a net's watchers from
/// another's.
pub(super) type WaitId = u64;

/// Something a wait asks the simulation to arrange.
pub(super) enum Request {
    /// Wake at a time.
    Time(WaitId, Time, Waker),
    /// Wake at the next change of a net.
    Net(WaitId, NetId, Waker),
    /// Wake at the next change of a net that is not an edge of a clock.
    Wave(WaitId, NetId, Waker),
    /// The wait for a time is gone before its time came.
    CancelTime(WaitId, Time),
    /// The wait for a net is gone before the net changed.
    CancelNet(WaitId, NetId),
    CancelWave(WaitId, NetId),
}

#[derive(Default)]
struct SignalSlot {
    /// How often the signal has been raised.
    count: u64,
    waiters: Vec<(WaitId, Waker)>,
}

/// What the simulation and its tasks share, apart from the nets. The
/// simulation owns it and lends it to its tasks while they run.
pub(super) struct Scope {
    pub(super) sim: SimId,
    /// The instant being processed.
    pub(super) time: Cell<Time>,
    /// What tasks asked for in the current round.
    pub(super) effects: RefCell<Vec<Effect>>,
    /// What tasks reported in the current round, each named after the
    /// component of the handle it was reported with.
    pub(super) findings: RefCell<Vec<Finding>>,
    pub(super) requests: RefCell<Vec<Request>>,
    /// Tasks to run at the current instant.
    pub(super) woken: Arc<Woken<TaskId>>,
    next_wait: Cell<WaitId>,
    /// A task asked for the run to end.
    pub(super) stop: Cell<bool>,
    /// The first fault a task asked the run to stop with, and the component
    /// of the handle it asked with.
    pub(super) fault: RefCell<Option<(ComponentFault, ComponentId)>>,
    signals: RefCell<Vec<SignalSlot>>,
    pub(super) air: Air,
    /// Raised as the air changes.
    air_signal: Signal,
    /// The values of [`State`]s. One is out of its slot while it is used.
    states: RefCell<Vec<Option<Box<dyn Any + Send>>>>,
}

thread_local! {
    /// The scope and the nets of the simulation whose tasks are running.
    static SCOPE: Loan<Scope> = Loan::default();
    static NETS: Loan<Nets> = Loan::default();
}

const OUTSIDE: &str = "the simulation can only be looked at from inside a running task";
const ELSEWHERE: &str = "a handle can only be used in the simulation it came from";

/// Make `scope` and `nets` available to tasks while `run` executes.
pub(super) fn lend<R>(scope: &Scope, nets: &Nets, run: impl FnOnce() -> R) -> R {
    SCOPE.with(|lent| lent.lend(scope, || NETS.with(|lent| lent.lend(nets, run))))
}

/// Use the scope if `sim`'s is lent: a wait may be dropped at any time,
/// also with its simulation.
fn if_scope(sim: SimId, use_it: impl FnOnce(&Scope)) {
    SCOPE.with(|lent| {
        if lent.is_lent() {
            lent.with(OUTSIDE, |scope| {
                if scope.sim == sim {
                    use_it(scope);
                }
            });
        }
    });
}

/// Use the scope lent to the running task, which must be `sim`'s.
fn with_scope<R>(sim: SimId, use_it: impl FnOnce(&Scope) -> R) -> R {
    SCOPE.with(|lent| {
        lent.with(OUTSIDE, |scope| {
            assert_eq!(scope.sim, sim, "{ELSEWHERE}");
            use_it(scope)
        })
    })
}

/// Use the nets lent to the running task.
fn with_nets<R>(read: impl FnOnce(&Nets) -> R) -> R {
    NETS.with(|lent| lent.with(OUTSIDE, read))
}

impl Scope {
    pub(super) fn new() -> Scope {
        let sim = SimId::new();
        Scope {
            sim,
            time: Cell::default(),
            effects: RefCell::default(),
            findings: RefCell::default(),
            requests: RefCell::default(),
            woken: Arc::default(),
            next_wait: Cell::default(),
            stop: Cell::default(),
            fault: RefCell::default(),
            signals: RefCell::new(vec![SignalSlot::default()]),
            air: Air::default(),
            air_signal: Signal { sim, index: 0 },
            states: RefCell::default(),
        }
    }

    fn check(&self, sim: SimId) {
        assert_eq!(self.sim, sim, "{ELSEWHERE}");
    }

    pub(super) fn signal(&self) -> Signal {
        let mut signals = self.signals.borrow_mut();
        signals.push(SignalSlot { count: 0, waiters: Vec::new() });
        Signal { sim: self.sim, index: signals.len() as u32 - 1 }
    }

    pub(super) fn raise(&self, signal: Signal) {
        self.check(signal.sim);
        let slot = &mut self.signals.borrow_mut()[signal.index as usize];
        slot.count += 1;
        let waiters = std::mem::take(&mut slot.waiters);
        for (_, waker) in waiters {
            waker.wake();
        }
    }

    /// Have what `from` sends change at `time`, and tell those that wait.
    pub(super) fn air_change(&mut self, from: ComponentId, change: AirChange, time: Time) {
        self.air.change(from, change, time);
        self.raise(self.air_signal);
    }

    /// The waker to poll `task` with.
    pub(super) fn waker(&self, task: TaskId) -> Waker {
        Waker::from(Arc::new(TaskWaker { task, woken: self.woken.clone() }))
    }

    /// Whether what a wait waits for has happened.
    fn happened(&self, on: On) -> bool {
        match on {
            On::Time(time) => self.time.get() >= time,
            On::Net(net, seen) => with_nets(|nets| nets.changes(net) != seen),
            On::Wave(net, seen) => with_nets(|nets| nets.wave_changes(net) != seen),
            On::Signal(index, seen) => self.signals.borrow()[index as usize].count != seen,
        }
    }

    /// Leave `waker` where the event of `on` will find it.
    fn register(&self, on: On, waker: Waker) -> WaitId {
        let id = self.next_wait.get();
        self.next_wait.set(id + 1);
        match on {
            On::Time(time) => self.requests.borrow_mut().push(Request::Time(id, time, waker)),
            On::Net(net, _) => self.requests.borrow_mut().push(Request::Net(id, net, waker)),
            On::Wave(net, _) => self.requests.borrow_mut().push(Request::Wave(id, net, waker)),
            On::Signal(index, _) => {
                self.signals.borrow_mut()[index as usize].waiters.push((id, waker));
            }
        }
        id
    }

    /// Take back what [`Scope::register`] left. Harmless once the event
    /// has come.
    fn cancel(&self, on: On, id: WaitId) {
        match on {
            On::Time(time) => self.requests.borrow_mut().push(Request::CancelTime(id, time)),
            On::Net(net, _) => self.requests.borrow_mut().push(Request::CancelNet(id, net)),
            On::Wave(net, _) => self.requests.borrow_mut().push(Request::CancelWave(id, net)),
            On::Signal(index, _) => {
                // The waker is dropped after the borrow ends: dropping it
                // may run code of its own.
                let waiters = &mut self.signals.borrow_mut()[index as usize].waiters;
                let found = waiters.iter().position(|&(waiter, _)| waiter == id);
                let waker = found.map(|position| waiters.swap_remove(position));
                drop(waker);
            }
        }
    }

    pub(super) fn state<R: Send + 'static>(&self, value: R) -> State<R> {
        let mut states = self.states.borrow_mut();
        states.push(Some(Box::new(value)));
        State { sim: self.sim, index: states.len() as u32 - 1, marker: PhantomData }
    }

    /// Use a state's value. It is out of its slot meanwhile, so that `use_it`
    /// can use other states.
    pub(super) fn use_state<R: 'static, T>(
        &self,
        state: &State<R>,
        use_it: impl FnOnce(&mut R) -> T,
    ) -> T {
        self.check(state.sim);
        let index = state.index as usize;
        let mut value = self.states.borrow_mut()[index]
            .take()
            .expect("a state cannot be used while it is in use");
        let result = use_it(value.downcast_mut().expect("a state has the type of its handle"));
        self.states.borrow_mut()[index] = Some(value);
        result
    }
}

/// A task's handle to the simulation. It is `Copy`: pass it around freely.
///
/// It only works inside a running task: anywhere else there is no instant
/// being processed, and its methods panic.
#[derive(Clone, Copy, Debug)]
pub struct TaskCx {
    pub(super) sim: SimId,
    /// The component it was made in, which its findings name.
    pub(crate) component: ComponentId,
}

impl TaskCx {
    fn scope<R>(&self, use_it: impl FnOnce(&Scope) -> R) -> R {
        with_scope(self.sim, use_it)
    }

    /// The instant being processed.
    pub fn now(&self) -> Time {
        self.scope(|scope| scope.time.get())
    }

    /// Look at the nets.
    pub fn nets<T>(&self, read: impl FnOnce(&Nets) -> T) -> T {
        self.scope(|_| with_nets(read))
    }

    pub fn level(&self, net: NetId) -> Level {
        self.nets(|nets| nets.level(net))
    }

    /// What an input of the task's component reads `net` as, with
    /// `thresholds`, against the component's rails. See [`Nets::read`].
    ///
    /// A component without rails has nothing to compare the net with, so
    /// a net that is driven low or high reads as [`Level::Unknown`].
    pub fn read(&self, net: NetId, thresholds: Thresholds) -> Level {
        self.nets(|nets| match (nets.rails(self.component), nets.level(net)) {
            (Some(rails), _) => nets.read(net, rails, &thresholds.always()),
            (None, Level::Low | Level::High) => Level::Unknown,
            (None, level) => level,
        })
    }

    /// Change a driver at this instant. Nothing sees the change before the
    /// task's next wait.
    pub fn drive(&self, driver: DriverId, drive: Drive) {
        let time = self.now();
        self.effect(Effect::Drive { driver, drive, time });
    }

    /// Report something probably wrong. See [`crate::finding`].
    ///
    /// The finding names the component this handle was made in: see
    /// [`Sim::build`](super::Sim::build).
    pub fn report(&self, finding: Finding<()>) {
        let finding = finding.of(self.component);
        self.scope(|scope| scope.findings.borrow_mut().push(finding));
    }

    /// Stop the run with a fault: something this model refuses to guess
    /// its way past, such as an instruction of its part that it does not
    /// model. See [`crate::ComponentFault`].
    ///
    /// The run stops with [`Fault::Component`](crate::Fault::Component),
    /// naming the component this handle was made in: see
    /// [`Sim::build`](super::Sim::build).
    pub fn fault(&self, fault: ComponentFault) {
        self.scope(|scope| {
            scope.fault.borrow_mut().get_or_insert((fault, self.component));
        });
    }

    /// Look at the air.
    pub fn air<T>(&self, read: impl FnOnce(&Air) -> T) -> T {
        self.scope(|scope| read(&scope.air))
    }

    /// Wait for what is on the air to change, counting from this call: a
    /// carrier starts or ends, or bits have been sent.
    pub fn air_changed(&self) -> Wait {
        self.scope(|scope| scope.air_signal).wait()
    }

    /// Have the radio of the task's component put a carrier on the air, from
    /// this instant.
    pub fn air_start(&self, carrier: Carrier) {
        self.air_change(AirChange::Start(carrier));
    }

    /// The lowest `count` bits of `bits` have been sent on the carrier, the
    /// lowest first, from `from` until this instant. There are 1 to 8.
    pub fn air_send(&self, bits: u8, count: u32, from: Time) {
        self.air_change(AirChange::Bits { bits, count, from });
    }

    /// Take the carrier off the air at this instant.
    pub fn air_end(&self) {
        self.air_change(AirChange::End);
    }

    fn air_change(&self, change: AirChange) {
        self.effect(Effect::Air { from: self.component, change, time: self.now() });
    }

    /// Ask for a change to the simulation. A finding is reported, as
    /// [`TaskCx::report`] does.
    pub fn effect(&self, effect: Effect) {
        match effect {
            Effect::Finding(finding) => self.report(finding),
            effect => self.scope(|scope| scope.effects.borrow_mut().push(effect)),
        }
    }

    /// End the run that is in progress, once this instant is finished.
    pub fn stop(&self) {
        self.scope(|scope| scope.stop.set(true));
    }

    /// A new signal, for telling tasks that something happened.
    pub fn signal(&self) -> Signal {
        self.scope(Scope::signal)
    }

    /// New state to share with other tasks.
    pub fn state<R: Send + 'static>(&self, value: R) -> State<R> {
        self.scope(|scope| scope.state(value))
    }

    fn wait(&self, on: On) -> Wait {
        Wait { sim: self.sim, on, registered: None }
    }

    /// Wait until the given time. Returns at once if it has passed.
    pub fn until(&self, time: Time) -> Wait {
        self.wait(On::Time(time))
    }

    /// Wait for a span of time.
    pub fn delay(&self, span: Time) -> Wait {
        self.until(self.now() + span)
    }

    /// Wait for the net's level to change, counting from this call.
    ///
    /// Each edge of a clock on the net is a change, which costs an event: see
    /// [`TaskCx::wave_changed`].
    pub fn changed(&self, net: NetId) -> Wait {
        let seen = self.nets(|nets| nets.changes(net));
        self.wait(On::Net(net, seen))
    }

    /// Wait for what the net carries to change, or what an input on it reads,
    /// counting from this call: as [`TaskCx::changed`], but a clock changes
    /// only when it starts, stops or becomes another. In between, its edges
    /// follow from [`Nets::wave`] or [`Nets::reading_wave`].
    pub fn wave_changed(&self, net: NetId) -> Wait {
        let seen = self.nets(|nets| nets.wave_changes(net));
        self.wait(On::Wave(net, seen))
    }

    /// Wait for what a comparator reads to change, counting from this call,
    /// and return what it reads then: for `net` to cross the voltage that
    /// [`Nets::crossing_add`] registered it with, either way.
    pub async fn crossed(&self, crossing: InputId) -> Level {
        let (net, before) = self.nets(|nets| (nets.input_net(crossing), nets.reading(crossing)));
        loop {
            self.changed(net).await;
            let reading = self.nets(|nets| nets.reading(crossing));
            if reading != before {
                return reading;
            }
        }
    }

    /// Run `future`, but give up after `span`. Returns `None` if it did not
    /// finish in time.
    pub fn within<F: Future>(&self, span: Time, future: F) -> Within<F> {
        Within { future: Box::pin(future), deadline: self.delay(span) }
    }
}

#[derive(Clone, Copy)]
enum On {
    Time(Time),
    /// A net, and its change count when the wait began.
    Net(NetId, u64),
    /// As of [`Nets::wave_changes`].
    Wave(NetId, u64),
    /// A signal, and its count when the wait began.
    Signal(u32, u64),
}

/// A wait for one thing. Created by the methods of [`TaskCx`] and
/// [`Signal`].
pub struct Wait {
    sim: SimId,
    on: On,
    /// While the wait is pending: where its waker is, and which waker.
    registered: Option<(WaitId, Waker)>,
}

impl Wait {
    /// Take the waker back from where it was left, before the event has
    /// come.
    fn cancel(&mut self, scope: &Scope) {
        if let Some((id, _)) = self.registered.take() {
            scope.cancel(self.on, id);
        }
    }
}

impl Future for Wait {
    type Output = ();

    fn poll(mut self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<()> {
        let this = &mut *self;
        with_scope(this.sim, |scope| {
            if scope.happened(this.on) {
                // An event takes the wakers that were left with it before
                // any task runs, so there is nothing to take back.
                this.registered = None;
                return Poll::Ready(());
            }
            let waker = context.waker();
            if !this.registered.as_ref().is_some_and(|(_, left)| left.will_wake(waker)) {
                this.cancel(scope);
                this.registered = Some((scope.register(this.on, waker.clone()), waker.clone()));
            }
            Poll::Pending
        })
    }
}

impl Drop for Wait {
    fn drop(&mut self) {
        if self.registered.is_some() {
            if_scope(self.sim, |scope| self.cancel(scope));
        }
    }
}

/// See [`TaskCx::within`].
pub struct Within<F> {
    future: Pin<Box<F>>,
    deadline: Wait,
}

impl<F: Future> Future for Within<F> {
    type Output = Option<F::Output>;

    fn poll(mut self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<Self::Output> {
        if let Poll::Ready(output) = self.future.as_mut().poll(context) {
            return Poll::Ready(Some(output));
        }
        Pin::new(&mut self.deadline).poll(context).map(|()| None)
    }
}

/// Run two futures side by side until both have finished, such as the
/// transmitter and the receiver of a peripheral.
pub use futures_util::future::join;

/// Run futures side by side until one of them finishes. Returns its
/// position among them and its output, and drops the others.
///
/// When several could finish in the same poll, the first of them wins.
pub fn first<F: Future + Unpin>(futures: impl IntoIterator<Item = F>) -> First<F> {
    let futures: Vec<F> = futures.into_iter().collect();
    assert!(!futures.is_empty(), "the first of no futures would never come");
    First { futures }
}

/// See [`first`].
pub struct First<F> {
    futures: Vec<F>,
}

impl<F: Future + Unpin> Future for First<F> {
    type Output = (usize, F::Output);

    fn poll(mut self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<Self::Output> {
        for (index, future) in self.futures.iter_mut().enumerate() {
            if let Poll::Ready(output) = Pin::new(future).poll(context) {
                return Poll::Ready((index, output));
            }
        }
        Poll::Pending
    }
}

/// A way to tell tasks that something happened, without saying what.
///
/// A task that waits starts waiting when it calls
/// [`Signal::wait`]: a signal raised before that is not remembered, so the
/// task must check the state first and wait only if there is nothing to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Signal {
    sim: SimId,
    index: u32,
}

impl Signal {
    /// Wake the tasks that wait for this signal. They run at the current
    /// instant, the next time the simulation looks for work.
    ///
    /// Only inside a running task. Use [`Sim::raise`](super::Sim::raise)
    /// outside.
    pub fn raise(&self) {
        with_scope(self.sim, |scope| scope.raise(*self));
    }

    /// Wait for the signal to be raised, counting from this call.
    pub fn wait(&self) -> Wait {
        let seen = with_scope(self.sim, |scope| scope.signals.borrow()[self.index as usize].count);
        Wait { sim: self.sim, on: On::Signal(self.index, seen), registered: None }
    }
}

/// State shared between tasks, or between a task and other code.
///
/// Access is through closures, so a borrow cannot be held across an
/// `await`. Changing the state needs `&mut` on the handle, so that using
/// the same handle again inside the closure does not compile, instead of
/// failing when it runs.
///
/// Only inside a running task. Use [`Sim::with_state`](super::Sim::with_state)
/// outside.
#[derive(Debug)]
pub struct State<R> {
    sim: SimId,
    index: u32,
    marker: PhantomData<fn() -> R>,
}

impl<R> Clone for State<R> {
    fn clone(&self) -> Self {
        State { sim: self.sim, index: self.index, marker: PhantomData }
    }
}

impl<R: 'static> State<R> {
    /// Read the state.
    pub fn get<T>(&self, read: impl FnOnce(&R) -> T) -> T {
        with_scope(self.sim, |scope| scope.use_state(self, |value| read(value)))
    }

    /// Change the state.
    pub fn with<T>(&mut self, change: impl FnOnce(&mut R) -> T) -> T {
        with_scope(self.sim, |scope| scope.use_state(self, change))
    }
}

/// The [`State`]s of a simulation, for a device while it is polled. A device
/// runs outside the scope of the tasks, so it cannot use [`State::get`].
#[derive(Clone, Copy)]
pub(crate) struct States<'a>(pub(super) &'a Scope);

impl<'a> States<'a> {
    pub(crate) fn air(self) -> &'a Air {
        &self.0.air
    }

    /// How often the air has changed.
    pub(crate) fn air_changes(self) -> u64 {
        self.0.signals.borrow()[self.0.air_signal.index as usize].count
    }

    /// Wake `waker` the next time that the air changes, unless the wait, whose
    /// number this returns, is cancelled.
    pub(crate) fn air_wait(self, waker: Waker) -> WaitId {
        self.0.register(On::Signal(self.0.air_signal.index, 0), waker)
    }

    /// Forget a wait for the air, if it has not changed.
    pub(crate) fn air_cancel(self, wait: WaitId) {
        self.0.cancel(On::Signal(self.0.air_signal.index, 0), wait);
    }

    /// Read `state`.
    pub(super) fn get<R: 'static, T>(self, state: &State<R>, read: impl FnOnce(&R) -> T) -> T {
        self.0.use_state(state, |value| read(value))
    }
}

/// A spawned task, as seen from outside the simulation. Ask the simulation
/// about it: [`Sim::is_finished`](super::Sim::is_finished) and
/// [`Sim::result_take`](super::Sim::result_take).
#[derive(Debug)]
pub struct Task<T> {
    pub(super) id: TaskId,
    pub(super) sim: SimId,
    pub(super) marker: PhantomData<fn() -> T>,
}

impl<T> Task<T> {
    pub fn id(&self) -> TaskId {
        self.id
    }
}
