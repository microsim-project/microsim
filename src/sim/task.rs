//! Behaviour written as `async` code.
//!
//! A task is an `async` function that the simulation runs. It can wait for
//! things the simulation keeps track of: a time, an edge of a clock, a
//! change of a net, or a [`Signal`] that other code raises. Between waits
//! it runs without time passing.
//!
//! While it runs, a task sees the nets and clocks as they were when the
//! current instant's round of work began, exactly like any other device.
//! What it drives is applied when every task and device with something to
//! do in that round has run, so tasks that run at the same instant cannot
//! see each other's changes, and the order they run in does not matter.
//!
//! State that a task shares with other code of the same peripheral, such as
//! its registers, lives in a [`State`]. The pattern is that of a condition
//! variable: the state holds the facts, a signal only says "something
//! changed", and the task looks at the state again after waking.
//!
//! Every wait can tell by itself whether what it waits for has happened, so
//! waking a task for no reason is harmless, and waits can be combined, as
//! [`TaskCx::within`] does.
//!
//! Tasks are suspended Rust futures, so a simulation with tasks in it
//! cannot be copied or saved. Because a run is deterministic, any state can
//! be reached again by running from the start with the same inputs.

use std::cell::{Cell, RefCell};
use std::future::Future;
use std::pin::Pin;
use std::ptr;
use std::rc::Rc;
use std::task::{Context, Poll};

use super::net::{Drive, DriverId, Level, NetId, Nets};
use super::{Clock, ClockId, Effect, Time};

/// The simulation as a task or device may look at it: read-only.
pub struct View<'a> {
    /// The instant being processed.
    pub time: Time,
    pub nets: &'a Nets,
    pub clocks: &'a [Clock],
}

impl View<'_> {
    pub fn clock(&self, id: ClockId) -> &Clock {
        id.of(self.clocks)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TaskId(pub(super) u32);

/// Something a task waits for that the simulation has to arrange.
pub(super) enum Request {
    Time(Time),
    Edge(ClockId, u64),
    Net(NetId),
}

/// What the simulation and its tasks share.
///
/// The futures of tasks are owned by the simulation and outlive every
/// borrow of it, so they cannot hold references to the nets. Instead, the
/// simulation lends them a [`View`] through here each time it runs them.
pub(super) struct Scope {
    /// The view lent for the duration of [`Scope::enter`]; null otherwise.
    view: Cell<*const View<'static>>,
    /// The task being run.
    pub(super) current: Cell<Option<TaskId>>,
    /// What tasks asked for in the current round.
    pub(super) effects: RefCell<Vec<Effect>>,
    pub(super) requests: RefCell<Vec<(TaskId, Request)>>,
    /// Tasks to run at the current instant: new ones, and those waiting
    /// for a signal that was raised.
    pub(super) ready: RefCell<Vec<TaskId>>,
    /// A task asked for the run to end.
    pub(super) stop: Cell<bool>,
}

impl Scope {
    pub(super) fn new() -> Scope {
        Scope {
            view: Cell::new(ptr::null()),
            current: Cell::new(None),
            effects: RefCell::new(Vec::new()),
            requests: RefCell::new(Vec::new()),
            ready: RefCell::new(Vec::new()),
            stop: Cell::new(false),
        }
    }

    /// Lend `view` to tasks while `run` executes.
    pub(super) fn enter<T>(&self, view: &View<'_>, run: impl FnOnce() -> T) -> T {
        /// Takes the view back, also when `run` panics.
        struct Reset<'a>(&'a Cell<*const View<'static>>);
        impl Drop for Reset<'_> {
            fn drop(&mut self) {
                self.0.set(ptr::null());
            }
        }

        assert!(self.view.get().is_null(), "tasks are already running");
        // Only the lifetime changes. `with_view` is the only reader, and
        // gives out nothing that outlives the call to `run`.
        self.view.set(ptr::from_ref(view).cast());
        let _reset = Reset(&self.view);
        run()
    }

    /// Use the view the simulation has lent.
    fn with_view<T>(&self, read: impl FnOnce(&View<'_>) -> T) -> T {
        let view = self.view.get();
        assert!(!view.is_null(), "the simulation can only be looked at from inside a running task");
        // SAFETY: the pointer is non-null only during `enter`, which holds
        // a shared borrow of the view (and so of the nets and clocks behind
        // it) for all of that time and clears the pointer before it
        // returns or unwinds. `read` must accept a view of any lifetime, so
        // it cannot keep the reference or anything borrowed from it, and
        // `T` is chosen by the caller before that lifetime exists.
        read(unsafe { &*view })
    }
}

/// A task's handle to the simulation. Cheap to clone.
///
/// It only works inside a running task: anywhere else there is no instant
/// being processed, and its methods panic.
#[derive(Clone)]
pub struct TaskCx {
    pub(super) scope: Rc<Scope>,
}

impl TaskCx {
    /// The instant being processed.
    pub fn now(&self) -> Time {
        self.view(|view| view.time)
    }

    /// Look at the nets and clocks.
    pub fn view<T>(&self, read: impl FnOnce(&View<'_>) -> T) -> T {
        self.scope.with_view(read)
    }

    pub fn level(&self, net: NetId) -> Level {
        self.view(|view| view.nets.level(net))
    }

    /// The number of the clock's edge at this instant, or of its next edge
    /// if this instant is between two.
    pub fn edge(&self, clock: ClockId) -> u64 {
        self.view(|view| view.clock(clock).edge_at_or_after(view.time))
    }

    /// Change a driver at this instant. Nothing sees the change before the
    /// task's next wait.
    pub fn drive(&self, driver: DriverId, drive: Drive) {
        let time = self.now();
        self.effect(Effect::Drive { driver, drive, time });
    }

    /// Ask for a change to the simulation.
    pub fn effect(&self, effect: Effect) {
        self.scope.effects.borrow_mut().push(effect);
    }

    /// End the run that is in progress, once this instant is finished.
    pub fn stop(&self) {
        self.scope.stop.set(true);
    }

    fn wait(&self, on: On) -> Wait {
        Wait { scope: self.scope.clone(), on }
    }

    /// Wait until the given time. Returns at once if it has passed.
    pub fn until(&self, time: Time) -> Wait {
        self.wait(On::Time(time))
    }

    /// Wait for a span of time.
    pub fn delay(&self, span: Time) -> Wait {
        self.until(self.now() + span)
    }

    /// Wait for a numbered edge of a clock. Returns at once if it has
    /// passed. If the clock's frequency changes meanwhile, the wait ends
    /// when the edge really comes.
    pub fn until_edge(&self, clock: ClockId, edge: u64) -> Wait {
        self.wait(On::Edge(clock, edge))
    }

    /// Wait for `count` more edges of a clock.
    pub fn edges(&self, clock: ClockId, count: u64) -> Wait {
        self.until_edge(clock, self.edge(clock) + count)
    }

    /// Wait for the net's level to change, counting from this call.
    pub fn changed(&self, net: NetId) -> Wait {
        let seen = self.view(|view| view.nets.changes(net));
        self.wait(On::Net(net, seen))
    }

    /// Run `future`, but give up after `span`. Returns `None` if it did not
    /// finish in time.
    pub fn within<F: Future>(&self, span: Time, future: F) -> Within<F> {
        Within { future: Box::pin(future), deadline: self.delay(span) }
    }
}

enum On {
    Time(Time),
    Edge(ClockId, u64),
    /// A net, and its change count when the wait began.
    Net(NetId, u64),
    /// A signal, and its count when the wait began.
    Signal(Signal, u64),
}

/// A wait for one thing. Created by the methods of [`TaskCx`] and
/// [`Signal`].
pub struct Wait {
    scope: Rc<Scope>,
    on: On,
}

impl Future for Wait {
    type Output = ();

    fn poll(self: Pin<&mut Self>, _: &mut Context<'_>) -> Poll<()> {
        let scope = &self.scope;
        let done = match &self.on {
            On::Time(time) => scope.with_view(|view| view.time >= *time),
            On::Edge(clock, edge) => scope.with_view(|view| view.clock(*clock).time_of_edge(*edge) <= view.time),
            On::Net(net, seen) => scope.with_view(|view| view.nets.changes(*net) != *seen),
            On::Signal(signal, seen) => signal.inner.count.get() != *seen,
        };
        if done {
            return Poll::Ready(());
        }
        let task = scope.current.get().expect("waits can only be awaited inside a task");
        let request = match &self.on {
            On::Time(time) => Request::Time(*time),
            On::Edge(clock, edge) => Request::Edge(*clock, *edge),
            On::Net(net, _) => Request::Net(*net),
            On::Signal(signal, _) => {
                let mut waiters = signal.inner.waiters.borrow_mut();
                if !waiters.contains(&task) {
                    waiters.push(task);
                }
                return Poll::Pending;
            }
        };
        scope.requests.borrow_mut().push((task, request));
        Poll::Pending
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

/// A way to tell tasks that something happened, without saying what.
///
/// Typically raised by the register side of a peripheral when the bus
/// writes a register. A task that waits starts waiting when it calls
/// [`Signal::wait`]: a signal raised before that is not remembered, so the
/// task must check the state first and wait only if there is nothing to do.
#[derive(Clone)]
pub struct Signal {
    inner: Rc<SignalInner>,
}

struct SignalInner {
    scope: Rc<Scope>,
    /// How often the signal has been raised.
    count: Cell<u64>,
    waiters: RefCell<Vec<TaskId>>,
}

impl Signal {
    pub(super) fn new(scope: Rc<Scope>) -> Signal {
        Signal { inner: Rc::new(SignalInner { scope, count: Cell::new(0), waiters: RefCell::new(Vec::new()) }) }
    }

    /// Wake the tasks that wait for this signal. They run at the current
    /// instant, the next time the simulation looks for work.
    pub fn raise(&self) {
        self.inner.count.set(self.inner.count.get() + 1);
        self.inner.scope.ready.borrow_mut().append(&mut self.inner.waiters.borrow_mut());
    }

    /// Wait for the signal to be raised, counting from this call.
    pub fn wait(&self) -> Wait {
        Wait { scope: self.inner.scope.clone(), on: On::Signal(self.clone(), self.inner.count.get()) }
    }
}

/// State shared between the tasks of a peripheral and its other code.
///
/// Access is through closures, so a borrow cannot be held across an
/// `await`. Changing the state needs `&mut` on the handle, so that using
/// the same handle again inside the closure does not compile, instead of
/// failing when it runs.
pub struct State<R> {
    inner: Rc<RefCell<R>>,
}

impl<R> Clone for State<R> {
    fn clone(&self) -> Self {
        State { inner: self.inner.clone() }
    }
}

impl<R> State<R> {
    pub fn new(state: R) -> Self {
        State { inner: Rc::new(RefCell::new(state)) }
    }

    /// Read the state.
    pub fn get<T>(&self, read: impl FnOnce(&R) -> T) -> T {
        read(&self.inner.borrow())
    }

    /// Change the state.
    pub fn with<T>(&mut self, change: impl FnOnce(&mut R) -> T) -> T {
        change(&mut self.inner.borrow_mut())
    }
}

/// A spawned task, as seen from outside the simulation.
pub struct Task<T> {
    pub(super) id: TaskId,
    pub(super) result: Rc<RefCell<Option<T>>>,
}

impl<T> Task<T> {
    pub fn id(&self) -> TaskId {
        self.id
    }

    /// Whether the task has run to its end and its result is still here.
    pub fn is_finished(&self) -> bool {
        self.result.borrow().is_some()
    }

    /// What the task returned, if it has finished. Only the first call
    /// gets it.
    pub fn take(&self) -> Option<T> {
        self.result.borrow_mut().take()
    }
}
