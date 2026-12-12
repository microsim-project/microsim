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
//! Tasks are suspended Rust futures, so a simulation with tasks in it
//! cannot be copied or saved. Because a run is deterministic, any state can
//! be reached again by running from the start with the same inputs.

use std::cell::{Cell, RefCell};
use std::future::Future;
use std::pin::Pin;
use std::rc::Rc;
use std::task::{Context, Poll};

use super::loan::Loan;
use super::net::{Drive, DriverId, Level, NetId, Nets};
use super::{Effect, Time};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TaskId(pub(super) u32);

/// Something a task waits for that the simulation has to arrange.
pub(super) enum Request {
    Time(Time),
    Net(NetId),
}

/// What the simulation and its tasks share.
#[derive(Default)]
pub(super) struct Scope {
    /// The instant being processed.
    pub(super) time: Cell<Time>,
    /// The nets, while tasks run.
    pub(super) nets: Loan<Nets>,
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

const OUTSIDE: &str = "the simulation can only be looked at from inside a running task";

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
        self.nets(|_| self.scope.time.get())
    }

    /// Look at the nets.
    pub fn nets<T>(&self, read: impl FnOnce(&Nets) -> T) -> T {
        self.scope.nets.with(OUTSIDE, read)
    }

    pub fn level(&self, net: NetId) -> Level {
        self.nets(|nets| nets.level(net))
    }

    /// Change a driver at this instant. Nothing sees the change before the
    /// task's next wait.
    pub fn drive(&self, driver: DriverId, drive: Drive) {
        let time = self.now();
        self.effect(Effect::Drive { driver, drive, time });
    }

    /// Report something probably wrong. See [`crate::finding`].
    pub fn report(&self, finding: crate::Finding) {
        self.effect(Effect::Finding(finding));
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

    /// Wait for the net's level to change, counting from this call.
    pub fn changed(&self, net: NetId) -> Wait {
        let seen = self.nets(|nets| nets.changes(net));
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
            On::Time(time) => scope.nets.with(OUTSIDE, |_| scope.time.get() >= *time),
            On::Net(net, seen) => scope.nets.with(OUTSIDE, |nets| nets.changes(*net) != *seen),
            On::Signal(signal, seen) => signal.inner.count.get() != *seen,
        };
        if done {
            return Poll::Ready(());
        }
        let task = scope.current.get().expect("waits can only be awaited inside a task");
        let request = match &self.on {
            On::Time(time) => Request::Time(*time),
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

/// Run two futures side by side until both have finished.
pub fn join<A: Future, B: Future>(a: A, b: B) -> Join<A, B> {
    Join { a: Box::pin(a), b: Box::pin(b), a_out: None, b_out: None }
}

/// See [`join`].
pub struct Join<A: Future, B: Future> {
    a: Pin<Box<A>>,
    b: Pin<Box<B>>,
    a_out: Option<A::Output>,
    b_out: Option<B::Output>,
}

impl<A: Future, B: Future> Unpin for Join<A, B> {}

impl<A: Future, B: Future> Future for Join<A, B> {
    type Output = (A::Output, B::Output);

    fn poll(mut self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<Self::Output> {
        let this = &mut *self;
        if this.a_out.is_none()
            && let Poll::Ready(out) = this.a.as_mut().poll(context)
        {
            this.a_out = Some(out);
        }
        if this.b_out.is_none()
            && let Poll::Ready(out) = this.b.as_mut().poll(context)
        {
            this.b_out = Some(out);
        }
        if this.a_out.is_some() && this.b_out.is_some() {
            return Poll::Ready((
                this.a_out.take().expect("checked"),
                this.b_out.take().expect("checked"),
            ));
        }
        Poll::Pending
    }
}

/// A way to tell tasks that something happened, without saying what.
///
/// A task that waits starts waiting when it calls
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
        Signal {
            inner: Rc::new(SignalInner {
                scope,
                count: Cell::new(0),
                waiters: RefCell::new(Vec::new()),
            }),
        }
    }

    /// Wake the tasks that wait for this signal. They run at the current
    /// instant, the next time the simulation looks for work.
    pub fn raise(&self) {
        self.inner.count.set(self.inner.count.get() + 1);
        self.inner.scope.ready.borrow_mut().append(&mut self.inner.waiters.borrow_mut());
    }

    /// Wait for the signal to be raised, counting from this call.
    pub fn wait(&self) -> Wait {
        Wait {
            scope: self.inner.scope.clone(),
            on: On::Signal(self.clone(), self.inner.count.get()),
        }
    }
}

/// State shared between tasks, or between a task and other code.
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
