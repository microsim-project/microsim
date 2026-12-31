//! What lets an instruction wait for a peripheral, the same for every core.
//!
//! A core runs a step in two parts. The first cannot suspend, and most
//! steps finish in it. What is left, such as an access the bus leaves to
//! whoever runs the core, is the slow part: a future that may wait for
//! that access while the rest of the simulation runs. Each core writes its
//! own slow part, with a [`Cx`] to reach the core and the bus, and runs it
//! with [`finish_at_once`], [`finish`] and [`resume`].

use std::any::TypeId;
use std::convert::Infallible;
use std::marker::PhantomData;
use std::pin::{Pin, pin};
use std::sync::atomic::{AtomicU64, Ordering};
use std::task::{Context, Poll, Waker};

use microsim_core::ComponentFault;
use microsim_core::sim::LoanMut;

use crate::{Answer, Bus, Cycles, Rights, Size};

/// The ids of cores, of every kind, so that no two cores share one.
static NEXT_ID: AtomicU64 = AtomicU64::new(0);

/// A new core's id.
pub(crate) fn next_id() -> u64 {
    NEXT_ID.fetch_add(1, Ordering::Relaxed)
}

/// What a core's slow part has to finish with.
pub(crate) type Finished = Result<Cycles, ComponentFault>;

/// A core whose steps may have a slow part.
pub(crate) trait Stepping: Send + 'static {
    /// The core's id, from [`next_id`].
    fn id(&self) -> u64;

    /// Where the core keeps the slow part of a step while it waits.
    fn waiting(&mut self) -> &mut Option<Waiting>;
}

/// The slow part of a step that waits for an access, and the type of the
/// bus's requests it was started with.
pub(crate) struct Waiting {
    future: Pin<Box<dyn Future<Output = Finished> + Send>>,
    io: TypeId,
}

impl std::fmt::Debug for Waiting {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Waiting")
    }
}

/// How the slow part of a step went.
pub(crate) enum Slowly<Io> {
    Done(Finished),
    /// It waits for this access, which the bus left to whoever runs the
    /// core. [`resume`] carries on with the result.
    Waiting(Io),
}

/// Between the slow part of a step and whoever runs it: the access it
/// waits for, then what that came to.
enum Exchange<Io> {
    Idle,
    Asked(Io),
    Answered(Result<u32, ComponentFault>),
}

/// What the slow part of a step is lent while it runs.
struct Parts<'a, C, Io> {
    core: &'a mut C,
    bus: &'a mut dyn Bus<Io = Io>,
    exchange: &'a mut Exchange<Io>,
}

thread_local! {
    /// The [`Parts`] of the step being polled, with its core's id.
    static PARTS: LoanMut = const { LoanMut::new() };
}

const OUTSIDE: &str = "a step's context only works while the step runs, \
                       and not while it is already in use";
const ELSEWHERE: &str = "a step's context only works for its own core";

/// The slow part of a step's handle to its core and its bus.
///
/// The slow part of a step is a future that may wait for an access while
/// the rest of the simulation runs, so it cannot hold a borrow of the core
/// or the bus. It holds this instead, which reaches them only while it is
/// polled, and only within a call that cannot `await`.
pub(crate) struct Cx<C, Io> {
    /// The core's id.
    owner: u64,
    _parts: PhantomData<fn() -> (C, Io)>,
}

impl<C: Stepping, Io> Cx<C, Io> {
    pub(crate) fn new(owner: u64) -> Self {
        Cx { owner, _parts: PhantomData }
    }

    /// Use what is lent. Panics outside a poll, inside another use, and
    /// for another core's step.
    #[expect(unsafe_code, reason = "the core's step borrows the core and bus through a loan")]
    fn parts<R>(&self, use_them: impl FnOnce(&mut Parts<'_, C, Io>) -> R) -> R {
        let (pointer, _taken) = LoanMut::take(&PARTS, self.owner, OUTSIDE, ELSEWHERE);
        // SAFETY: `poll_slow` lends a pointer to its `Parts<'_, C, Io>` for
        // the duration of the poll, with the core's id. Ids are unique
        // across cores of every type, so the core lent is a `C`. The core's
        // step was made with the same `Io` as the bus it is polled with, as
        // `carry_on` checks. The pointer is out of the loan until `_taken`
        // drops, so this is the only reference to it. The closure must
        // accept references of any lifetime, so it cannot keep them, and
        // its result's type is chosen before those lifetimes exist.
        use_them(unsafe { &mut *pointer.cast::<Parts<'_, C, Io>>() })
    }

    /// Use the core and the bus.
    pub(crate) fn with<R>(&self, use_them: impl FnOnce(&mut C, &mut dyn Bus<Io = Io>) -> R) -> R {
        self.parts(|parts| use_them(parts.core, parts.bus))
    }

    /// Wait for whoever runs the core to perform `io`, and take its result.
    pub(crate) async fn ask(&self, io: Io) -> Result<u32, ComponentFault> {
        self.parts(|parts| *parts.exchange = Exchange::Asked(io));
        Suspend(false).await;
        self.parts(|parts| match std::mem::replace(parts.exchange, Exchange::Idle) {
            Exchange::Answered(answer) => answer,
            _ => unreachable!("a step carried on without the result of its access"),
        })
    }

    pub(crate) async fn read(
        &self,
        addr: u32,
        size: Size,
        cycle: Cycles,
    ) -> Result<u32, ComponentFault> {
        self.read_as(addr, size, |_| Rights::ALL, cycle).await
    }

    /// As [`Cx::read`], with the rights that `rights` finds if they matter.
    pub(crate) async fn read_as(
        &self,
        addr: u32,
        size: Size,
        rights: impl Fn(&C) -> Rights,
        cycle: Cycles,
    ) -> Result<u32, ComponentFault> {
        match self.with(|core, bus| bus.read(addr, size, &|| rights(core), cycle))? {
            Answer::Now(value) => Ok(value),
            Answer::Io(io) => self.ask(io).await,
        }
    }

    pub(crate) async fn write(
        &self,
        addr: u32,
        size: Size,
        value: u32,
        cycle: Cycles,
    ) -> Result<(), ComponentFault> {
        self.write_as(addr, size, value, |_| Rights::ALL, cycle).await
    }

    /// As [`Cx::write`], with the rights that `rights` finds if they matter.
    pub(crate) async fn write_as(
        &self,
        addr: u32,
        size: Size,
        value: u32,
        rights: impl Fn(&C) -> Rights,
        cycle: Cycles,
    ) -> Result<(), ComponentFault> {
        match self.with(|core, bus| bus.write(addr, size, value, &|| rights(core), cycle))? {
            Answer::Now(()) => Ok(()),
            Answer::Io(io) => self.ask(io).await.map(|_| ()),
        }
    }

    /// Fetch one halfword of an instruction.
    pub(crate) async fn fetch(&self, addr: u32) -> Result<u16, ComponentFault> {
        self.fetch_as(addr, |_| Rights::ALL).await
    }

    /// As [`Cx::fetch`], with the rights that `rights` finds if they matter.
    pub(crate) async fn fetch_as(
        &self,
        addr: u32,
        rights: impl Fn(&C) -> Rights,
    ) -> Result<u16, ComponentFault> {
        let io = match self.with(|core, bus| bus.fetch(addr, &|| rights(core)))? {
            Answer::Now(half) => return Ok(half),
            Answer::Io(io) => io,
        };
        match self.ask(io).await {
            Ok(half) => Ok(half as u16),
            // Nothing is at the address: say that it was a fetch.
            Err(ComponentFault::BadDataAddress { addr: bad }) if bad == addr => {
                Err(ComponentFault::BadProgramAddress { word_addr: addr })
            }
            Err(fault) => Err(fault),
        }
    }
}

/// Suspends once.
struct Suspend(bool);

impl Future for Suspend {
    type Output = ();

    fn poll(mut self: Pin<&mut Self>, _: &mut Context<'_>) -> Poll<()> {
        if std::mem::replace(&mut self.0, true) { Poll::Ready(()) } else { Poll::Pending }
    }
}

/// Run the slow part of a step, `slow`, on a bus that never leaves an
/// access to anyone else.
pub(crate) fn finish_at_once<C: Stepping, F: Future<Output = Finished>>(
    core: &mut C,
    bus: &mut dyn Bus<Io = Infallible>,
    slow: impl FnOnce(Cx<C, Infallible>) -> F,
) -> Finished {
    let future = pin!(slow(Cx::new(core.id())));
    match poll_slow(core, future, bus, &mut Exchange::Idle) {
        Poll::Ready(result) => result,
        Poll::Pending => unreachable!("a step waited on a bus that never leaves an access"),
    }
}

/// Run the slow part of a step, `slow`. It may wait for an access that the
/// bus leaves to whoever runs the core: then the core keeps it until
/// [`resume`].
pub(crate) fn finish<C: Stepping, B: Bus, F>(
    core: &mut C,
    bus: &mut B,
    slow: impl FnOnce(Cx<C, B::Io>) -> F,
) -> Slowly<B::Io>
where
    B::Io: Send + 'static,
    F: Future<Output = Finished> + Send + 'static,
{
    let future = Box::pin(slow(Cx::new(core.id())));
    *core.waiting() = Some(Waiting { future, io: TypeId::of::<B::Io>() });
    carry_on(core, bus, Exchange::Idle)
}

/// Carry on with the step that waits, now that its access came to
/// `answer`.
pub(crate) fn resume<C: Stepping, B: Bus>(
    core: &mut C,
    bus: &mut B,
    answer: Result<u32, ComponentFault>,
) -> Slowly<B::Io>
where
    B::Io: 'static,
{
    carry_on(core, bus, Exchange::Answered(answer))
}

fn carry_on<C: Stepping, B: Bus>(
    core: &mut C,
    bus: &mut B,
    mut exchange: Exchange<B::Io>,
) -> Slowly<B::Io>
where
    B::Io: 'static,
{
    let mut waiting = core.waiting().take().expect("a step waits");
    assert_eq!(waiting.io, TypeId::of::<B::Io>(), "a step resumed on another kind of bus");
    match poll_slow(core, waiting.future.as_mut(), bus, &mut exchange) {
        Poll::Ready(result) => Slowly::Done(result),
        Poll::Pending => {
            *core.waiting() = Some(waiting);
            match exchange {
                Exchange::Asked(io) => Slowly::Waiting(io),
                _ => unreachable!("a step waited for nothing"),
            }
        }
    }
}

/// Poll the slow part of a step, with the core, `bus` and `exchange` lent
/// to it.
fn poll_slow<C: Stepping, F: Future + ?Sized, Io>(
    core: &mut C,
    future: Pin<&mut F>,
    bus: &mut dyn Bus<Io = Io>,
    exchange: &mut Exchange<Io>,
) -> Poll<F::Output> {
    let owner = core.id();
    let mut parts = Parts { core, bus, exchange };
    LoanMut::lend(&PARTS, owner, (&raw mut parts).cast(), || {
        future.poll(&mut Context::from_waker(Waker::noop()))
    })
}
