//! Peripherals written as `async` code.
//!
//! An async peripheral is two things: its registers, a plain struct that
//! implements [`Registers`] for what a bus access does; and one `async`
//! function for everything that happens over time. The function gets a
//! [`Cx`], through which it reaches the registers, waits for cycles of its
//! clock, for nets and for register writes, and drives pins.
//!
//! ```ignore
//! async fn transmit(cx: &Cx<Regs>) {
//!     loop {
//!         while cx.regs(|regs| regs.buffer.is_none()) {
//!             cx.written().await;
//!         }
//!         cx.drive(TXD, Drive::Low);
//!         cx.clocks(16).await;
//!         // ...
//!     }
//! }
//! ```
//!
//! [`Async`] puts the two together into a [`Peripheral`]. The function
//! runs whenever something it waits for has happened; a register write
//! always counts, and so does a handler entry that clears a flag. A net that
//! changes between two edges of the chip's clock has it run at the next, unless
//! it is made to run [`Async::between_edges`]. Parts that go
//! on side by side, such as a transmitter and a receiver, are joined with
//! [`crate::sim::join`].
//!
//! A wait that is not over leaves the waker it was polled with with its
//! chip, or with the registers for a write, and the chip polls the
//! peripheral when one of them is woken. So futures from elsewhere work
//! inside the function too. Polled by hand, without a chip, the function
//! runs at every poll, and [`Waits`](super::Waits) keeps track of what it
//! waits for.
//!
//! Like anything else in the simulation, the function sees the nets as they
//! are at the start of the instant, and what it drives is applied when
//! everything at that instant has run.

#![expect(
    unsafe_code,
    reason = "the registers and the bus are reached through loans, valid only while lent"
)]

use std::future::Future;
use std::marker::PhantomData;
use std::pin::Pin;
use std::sync::atomic::{AtomicU64, Ordering};
use std::task::{Context, Poll, Waker};
use std::thread::LocalKey;

use super::{
    BusCx, BusError, MemoryMapped, PeekCx, Peripheral, Reset, Signal, Size, WaitFor, WaitRequest,
};
use crate::chip::IoAccess;
use crate::fault::PeripheralFault;
use crate::finding::Finding;
use crate::sim::net::{Drive, DriverId, InputId, Level, NetId, Nets};
use crate::sim::{AsyncCx, Clock, Effect, LoanMut, Taken, Time};

/// The register side of an async peripheral: register access, and what
/// the peripheral adds to it.
pub trait Registers: MemoryMapped + Send + 'static {
    /// The interrupts requested at the clock edge `cycle`, one bit per
    /// vector number.
    fn interrupts(&self, _cycle: u64) -> u64 {
        0
    }

    /// Which of the peripheral's sources request the interrupt `line` at
    /// the clock edge `cycle`. See [`Peripheral::interrupt_sources`].
    fn interrupt_sources(&self, _line: u32, _cycle: u64) -> u32 {
        1
    }

    /// Whether the registers read which sources request each interrupt
    /// line. See [`Peripheral::reads_interrupt_sources`].
    fn reads_interrupt_sources(&self) -> bool {
        false
    }

    /// The CPU has entered the handler for `vector`, at `cx.cycle`.
    /// Returns whether that changed a register, such as a flag that the
    /// handler clears. Like a write, such a change wakes the function's
    /// waits for writes.
    fn acknowledge(&mut self, _vector: u32, _cx: &mut BusCx) -> bool {
        false
    }

    /// The core has gone to sleep in `mode`, or woken with `None`, at
    /// `cx.cycle`. Returns whether that changed a register. Like a write,
    /// such a change wakes the function's waits for writes. See
    /// [`Peripheral::sleep`].
    fn sleep(&mut self, _mode: Option<u32>, _cx: &mut BusCx) -> Result<bool, PeripheralFault> {
        Ok(false)
    }

    /// The core, or another peripheral, tells the peripheral something, at
    /// `cx.cycle`. Like a write, that wakes the function's waits for writes.
    /// See [`Peripheral::signal`].
    fn signal(&mut self, _signal: Signal, _cx: &mut BusCx) -> Result<(), PeripheralFault> {
        Err(PeripheralFault::Unmodelled { what: "a signal from the core" })
    }

    /// The core asks the chip for a reset, at `cx.cycle`. Returns whether
    /// the peripheral takes the request. See [`Peripheral::reset_requested`].
    fn reset_requested(&mut self, _cx: &mut BusCx) -> bool {
        false
    }

    /// Put the registers as a reset after `cause` leaves them: by default as
    /// they were built, which `initial` is. The function starts again
    /// either way.
    ///
    /// A peripheral in a domain that only some resets reach, such as an
    /// STM32's RTC, keeps what the others leave alone. What the chip's
    /// peripherals share is back as it was built already, and this may change
    /// it before any peripheral runs.
    fn reset(&mut self, initial: &Self, _cause: Reset, _cx: &mut BusCx)
    where
        Self: Clone,
    {
        self.clone_from(initial);
    }

    /// Put the registers as they were built, which `initial` is, while the
    /// rest of the chip runs on, and take back what they did to what the
    /// chip's peripherals share. See [`Peripheral::reset_alone`].
    ///
    /// The function starts again. The pins are back as at power-on, so what
    /// this drives goes over that.
    fn reset_alone(&mut self, _initial: &Self, _cx: &mut BusCx) -> Result<(), PeripheralFault>
    where
        Self: Clone,
    {
        Err(PeripheralFault::Unmodelled { what: "a reset of it alone" })
    }
}

/// What the peripheral shares with its `async` function.
struct Shared<R> {
    regs: R,
    /// How often a register has been written.
    writes: u64,
    /// The access that the registers deferred, until the function takes
    /// it.
    deferred: Option<Deferred>,
    /// The waits for the next write, each with the waker it left.
    written: Vec<(u64, Waker)>,
    /// The number of the next wait, to tell them apart.
    next_wait: u64,
}

impl<R> Shared<R> {
    /// A register was written: wake the waits for that.
    fn wrote(&mut self) {
        self.writes += 1;
        for (_, waker) in self.written.drain(..) {
            waker.wake();
        }
    }
}

/// An access that the registers left for the function to answer, with
/// [`BusCx::defer`]. [`Cx::answer`] takes it back.
#[derive(Debug, PartialEq, Eq)]
pub struct Deferred {
    pub addr: u32,
    pub size: Size,
    /// The value, if the access is a write.
    pub write: Option<u32>,
}

// What a peripheral lends its function while it runs: its `Shared`, and
// the `BusCx` of the poll, each with the peripheral's id.
//
// The function's future is stored away between polls and outlives every
// borrow, so it cannot hold these. Its `Cx` holds only the id, and finds
// them here.
thread_local! {
    static SHARED: LoanMut = const { LoanMut::new() };
    static BUS: LoanMut = const { LoanMut::new() };
}

const OUTSIDE: &str = "a peripheral's context only works while its function runs, \
                       and not while it is already in use";
const ELSEWHERE: &str = "a peripheral's context only works in its own function";

/// An async peripheral's handle to its registers, its chip and the nets.
/// It is `Copy`: pass it around freely.
///
/// Its own methods count time in cycles of its clock: the chip's, or that
/// of the clock domain it is in. Through
/// [`AsyncCx`], it counts in [`Time`], as a task does.
pub struct Cx<R> {
    /// The [`Async`] this belongs to.
    id: u64,
    _regs: PhantomData<fn() -> R>,
}

impl<R> Clone for Cx<R> {
    fn clone(&self) -> Self {
        *self
    }
}

impl<R> Copy for Cx<R> {}

impl<R> Cx<R> {
    /// The pointer lent in `part`, taken out of it until the returned
    /// guard drops. Panics outside a poll, inside another use, and for
    /// another peripheral's.
    fn take(&self, part: &'static LocalKey<LoanMut>) -> (*mut (), Taken) {
        LoanMut::take(part, self.id, OUTSIDE, ELSEWHERE)
    }

    // SAFETY, for the three functions below: `Async::poll` lends the
    // pointers, derived from its `&mut self.shared` and its `&mut BusCx`,
    // for the duration of its future's poll, and takes them back before it
    // returns or unwinds. It does not touch either while it lends them. The
    // id says they are this `Cx`'s peripheral's, so `Shared<R>` is the type
    // behind the first. The closures must accept references of any
    // lifetime, so they cannot keep them or anything borrowed from them, and
    // their result's type is chosen before those lifetimes exist.

    /// Use the peripheral's [`Shared`].
    fn with_shared<T>(&self, use_it: impl FnOnce(&mut Shared<R>) -> T) -> T {
        let (pointer, _restore) = self.take(&SHARED);
        // SAFETY: see above. The pointer is out of `SHARED` until
        // `_restore` drops, so this is the only reference to it.
        use_it(unsafe { &mut *pointer.cast::<Shared<R>>() })
    }

    /// Use the [`BusCx`]. Only for code that does not run the caller's.
    fn with_bus<T>(&self, use_it: impl for<'b> FnOnce(&mut BusCx<'b>) -> T) -> T {
        let (pointer, _restore) = self.take(&BUS);
        // SAFETY: see above. The pointer is out of `BUS` until `_restore`
        // drops, so this is the only reference to the `BusCx`.
        use_it(unsafe { &mut *pointer.cast::<BusCx<'_>>() })
    }

    /// Use the registers. The borrow ends with the closure, so it cannot
    /// be held across an `await`. Do not use them again inside the
    /// closure.
    pub fn regs<T>(&self, access: impl FnOnce(&mut R) -> T) -> T {
        self.with_shared(|shared| access(&mut shared.regs))
    }

    /// Use the registers with what a register access gets, for what the
    /// function shares with the accesses, such as catching up to the cycle
    /// being processed. Do not use this `Cx` inside the closure.
    pub fn access<T>(&self, access: impl for<'b> FnOnce(&mut R, &mut BusCx<'b>) -> T) -> T {
        self.with_shared(|shared| self.with_bus(|bus| access(&mut shared.regs, bus)))
    }

    /// The cycle of its clock being processed.
    pub fn now(&self) -> u64 {
        self.with_bus(|bus| bus.cycle)
    }

    /// The chip's last reset, its cause and the cycle it began, if it had
    /// one since power-on. See [`BusCx::last_reset`].
    pub fn last_reset(&self) -> Option<(Reset, u64)> {
        self.with_bus(|bus| bus.last_reset())
    }

    /// The cycle from which the chip runs, or `None` while it is held in
    /// reset. See [`BusCx::running_since`].
    pub fn running_since(&self) -> Option<u64> {
        self.with_bus(|bus| bus.running_since())
    }

    /// When the chip got its supply. See [`BusCx::powered_at`].
    pub fn powered_at(&self) -> Time {
        self.with_bus(|bus| bus.powered_at())
    }

    /// Look at the nets, with its clock to tell when its cycles were.
    pub fn nets<T>(&self, read: impl FnOnce(&Nets, &Clock) -> T) -> T {
        let (pointer, restore) = self.take(&BUS);
        // SAFETY: see above `with_shared`. Only the references to the nets
        // and the clock are copied out, so no reference to the `BusCx` is
        // left once it is lent again, before `read` runs.
        let (nets, clock) = {
            let bus = unsafe { &*pointer.cast::<BusCx<'_>>() };
            (bus.nets, bus.clock)
        };
        drop(restore);
        read(nets, clock)
    }

    pub fn level(&self, net: NetId) -> Level {
        self.nets(|nets, _| nets.level(net))
    }

    /// Change a driver at the cycle being processed. Nothing sees the
    /// change before the next wait.
    pub fn drive(&self, driver: DriverId, drive: Drive) {
        self.with_bus(|bus| bus.drive(driver, drive));
    }

    /// Change a driver at the time being processed, for a path with no
    /// clock. See [`BusCx::pass_on`].
    pub fn pass_on(&self, driver: DriverId, drive: Drive) {
        self.with_bus(|bus| bus.pass_on(driver, drive));
    }

    /// Report something probably wrong. See [`crate::finding`].
    pub fn report(&self, finding: Finding<()>) {
        self.with_bus(|bus| bus.report(finding));
    }

    /// Read from the chip's bus, as a bus master such as a DMA does:
    /// memory, or another peripheral's register. The read is made at the
    /// cycle being processed, and the wait is over at that cycle too. See
    /// [`WaitRequest::Access`].
    pub async fn bus_read(&self, addr: u32, size: Size) -> Result<u32, BusError> {
        BusAccess { cx: self, access: IoAccess::Read(addr, size), wait: None }.await
    }

    /// Write to the chip's bus, as [`Cx::bus_read`] reads.
    pub async fn bus_write(&self, addr: u32, size: Size, value: u32) -> Result<(), BusError> {
        let access = IoAccess::Write(addr, size, value);
        BusAccess { cx: self, access, wait: None }.await.map(|_| ())
    }

    fn wait(&self, on: On) -> Wait<'_, R> {
        Wait { cx: self, on, registered: None }
    }

    /// Stop the machine with `fault`, for something the model does not
    /// cover: see [`BusCx::fault`].
    pub fn fault(&self, fault: PeripheralFault) {
        self.access(|_, bus| bus.fault(fault));
    }

    /// Wait until the given cycle. Returns at once if it has passed.
    pub fn until(&self, cycle: u64) -> Wait<'_, R> {
        self.wait(On::Cycle(cycle))
    }

    /// Wait for `count` cycles of its clock, however long they are.
    pub fn clocks(&self, count: u64) -> Wait<'_, R> {
        self.until(self.now() + count)
    }

    /// Whether the edge of its clock that [`Cx::now`] is has yet to come, for a
    /// function that runs [`Async::between_edges`].
    pub fn early(&self) -> bool {
        self.with_bus(|bus| bus.early())
    }

    /// Wait for the edge of its clock that [`Cx::now`] is, if it is yet to
    /// come. Returns at once if it has, and always in an oscillator.
    ///
    /// For a function that runs [`Async::between_edges`] for a part of what it
    /// does, and leaves the rest to the edge.
    pub fn edge(&self) -> Wait<'_, R> {
        self.wait(On::Edge(self.now()))
    }

    /// Wait for the net's level to change, counting from this call.
    pub fn changed(&self, net: NetId) -> Wait<'_, R> {
        self.wait(On::Net(net, self.nets(|nets, _| nets.changes(net))))
    }

    /// Wait for what the net carries to change, or what an input on it reads,
    /// counting from this call: as [`Cx::changed`], but a clock changes only
    /// when it starts, stops or becomes another.
    pub fn wave_changed(&self, net: NetId) -> Wait<'_, R> {
        self.wait(On::Wave(net, self.nets(|nets, _| nets.wave_changes(net))))
    }

    /// Wait for what a comparator reads to change, counting from this call,
    /// and return what it reads then: for its net to cross the voltage that
    /// [`Nets::add_crossing`] registered it with, either way.
    pub async fn crossed(&self, crossing: InputId) -> Level {
        let (net, before) = self.nets(|nets, _| (nets.input_net(crossing), nets.reading(crossing)));
        loop {
            self.changed(net).await;
            let reading = self.nets(|nets, _| nets.reading(crossing));
            if reading != before {
                return reading;
            }
        }
    }

    /// Wait for its clock to change its frequency, or to stop or start,
    /// counting from this call: for a peripheral that counts another clock,
    /// whose edges then fall at other cycles.
    pub fn clock_changed(&self) -> Wait<'_, R> {
        self.wait(On::Clock(self.nets(|_, clock| clock.changes())))
    }

    /// Wait for the chip to leave reset: for a peripheral that starts as
    /// the chip runs. Returns at once if it runs.
    pub fn running(&self) -> Wait<'_, R> {
        self.wait(On::Running)
    }

    /// Answer the access that the registers deferred with
    /// [`BusCx::defer`], at this cycle: what a read reads, or anything
    /// for a write. The instruction that waits for it carries on.
    pub fn answer(&self, _: Deferred, answer: Result<u32, PeripheralFault>) {
        self.access(|_, bus| bus.answer(answer));
    }

    /// Wait for the registers to defer an access, and take it. One that
    /// they deferred before this call counts.
    pub async fn deferred(&self) -> Deferred {
        loop {
            if let Some(deferred) = self.with_shared(|shared| shared.deferred.take()) {
                return deferred;
            }
            self.written().await;
        }
    }

    /// Wait for a register of this peripheral to be written, counting from
    /// this call. Which one and what value is for the registers to
    /// remember. A handler entry that changes a register counts as a
    /// write: see [`Registers::acknowledge`]. So does an access that the
    /// registers deferred.
    pub fn written(&self) -> Wait<'_, R> {
        self.wait(On::Written(self.with_shared(|shared| shared.writes)))
    }
}

impl<R> AsyncCx for Cx<R> {
    /// The time of the edge of its clock being processed.
    fn now(&self) -> Time {
        self.with_bus(|bus| bus.clock.time_of_edge(bus.cycle))
    }

    fn nets<T>(&self, read: impl FnOnce(&Nets) -> T) -> T {
        Cx::nets(self, |nets, _| read(nets))
    }

    fn drive(&self, driver: DriverId, drive: Drive) {
        Cx::drive(self, driver, drive);
    }

    fn report(&self, finding: Finding<()>) {
        Cx::report(self, finding);
    }

    fn unmodelled(&self, what: &'static str) {
        self.fault(PeripheralFault::Unmodelled { what });
    }

    fn undefined(&self, what: &'static str) {
        self.fault(PeripheralFault::Undefined { what });
    }

    /// Wait for the first edge of its clock at or after `time`.
    async fn until(&self, time: Time) {
        loop {
            // A change of the clock's frequency moves its edges, so the edge
            // is found again then.
            let edge = self.with_bus(|bus| bus.clock.edge_at_or_after(time));
            let (which, ()) =
                crate::sim::first([Cx::until(self, edge), self.clock_changed()]).await;
            if which == 0 {
                return;
            }
        }
    }

    fn changed(&self, net: NetId) -> impl Future<Output = ()> + Send {
        Cx::changed(self, net)
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum On {
    Cycle(u64),
    /// The edge of a cycle, and not only a poll before it that sees it.
    Edge(u64),
    /// A net, and its change count when the wait began.
    Net(NetId, u64),
    /// A net, and the change count of what it carries when the wait began.
    Wave(NetId, u64),
    /// The number of register writes when the wait began.
    Written(u64),
    /// The clock's change count when the wait began.
    Clock(usize),
    /// The chip running, out of reset.
    Running,
}

impl On {
    /// What the chip is asked to wait for, unless the registers see to it.
    fn for_chip(self) -> Option<WaitFor> {
        match self {
            On::Cycle(cycle) | On::Edge(cycle) => Some(WaitFor::Cycle(cycle)),
            On::Net(net, _) => Some(WaitFor::Net(net)),
            On::Wave(net, _) => Some(WaitFor::Wave(net)),
            On::Clock(_) => Some(WaitFor::Clock),
            On::Running => Some(WaitFor::Running),
            On::Written(_) => None,
        }
    }
}

/// A wait for one thing. Created by the methods of [`Cx`].
pub struct Wait<'a, R> {
    cx: &'a Cx<R>,
    on: On,
    /// While the wait is pending: its number, and the waker it left.
    registered: Option<(u64, Waker)>,
}

impl<R> Wait<'_, R> {
    /// Wait for the next change or write, counting from this call, if one has
    /// come. Otherwise the wait goes on as it is.
    ///
    /// For a function that waits for the same things again and again. It keeps
    /// its waits and renews them, which is cheaper than making them all anew
    /// when only one of them is over:
    ///
    /// ```
    /// # use microsim_core::peripheral::task::{Cx, Wait};
    /// # use microsim_core::sim::{first, net::NetId};
    /// # async fn follow<R>(cx: Cx<R>, input: NetId) {
    /// let mut waits = [cx.changed(input), cx.written()];
    /// loop {
    ///     // Do what the input and the registers say.
    ///     waits.iter_mut().for_each(Wait::renew);
    ///     first(&mut waits).await;
    /// }
    /// # }
    /// ```
    ///
    /// A wait for a cycle or for the chip to run has no next time: once over,
    /// it stays over.
    pub fn renew(&mut self) {
        let on = match self.on {
            On::Net(net, _) => On::Net(net, self.cx.with_bus(|bus| bus.nets.changes(net))),
            On::Wave(net, _) => On::Wave(net, self.cx.with_bus(|bus| bus.nets.wave_changes(net))),
            On::Written(_) => On::Written(self.cx.with_shared(|shared| shared.writes)),
            On::Clock(_) => On::Clock(self.cx.with_bus(|bus| bus.clock.changes())),
            On::Cycle(_) | On::Edge(_) | On::Running => return,
        };
        if on != self.on {
            self.cancel();
            self.on = on;
        }
    }

    /// Take the waker back from where it was left, before the event has
    /// come.
    fn cancel(&mut self) {
        let Some((id, _)) = self.registered.take() else { return };
        match self.on.for_chip() {
            Some(on) => self.cx.with_bus(|bus| bus.wait(WaitRequest::Cancel(id, on))),
            None => {
                // The waker is dropped after the use of what is shared
                // ends: dropping it may run code of its own.
                let waker = self.cx.with_shared(|shared| {
                    let found = shared.written.iter().position(|&(wait, _)| wait == id);
                    found.map(|position| shared.written.swap_remove(position))
                });
                drop(waker);
            }
        }
    }

    /// Leave `waker` where the event will find it.
    fn register(&mut self, waker: &Waker) {
        let on = self.on;
        let left = waker.clone();
        let id = self.cx.with_shared(|shared| {
            shared.next_wait += 1;
            let id = shared.next_wait;
            if let On::Written(_) = on {
                shared.written.push((id, left.clone()));
            }
            id
        });
        if let Some(on) = on.for_chip() {
            self.cx.with_bus(|bus| bus.wait(WaitRequest::Wait(id, on, left.clone())));
        }
        self.registered = Some((id, left));
    }
}

impl<R> Future for Wait<'_, R> {
    type Output = ();

    fn poll(mut self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<()> {
        let this = &mut *self;
        let done = match this.on {
            On::Cycle(cycle) => this.cx.with_bus(|bus| bus.cycle >= cycle),
            On::Edge(cycle) => {
                this.cx.with_bus(|bus| bus.cycle > cycle || (bus.cycle == cycle && !bus.early()))
            }
            On::Net(net, seen) => this.cx.with_bus(|bus| bus.nets.changes(net) != seen),
            On::Wave(net, seen) => this.cx.with_bus(|bus| bus.nets.wave_changes(net) != seen),
            On::Written(seen) => this.cx.with_shared(|shared| shared.writes != seen),
            On::Clock(seen) => this.cx.with_bus(|bus| bus.clock.changes() != seen),
            On::Running => this.cx.with_bus(|bus| bus.running_since().is_some()),
        };
        if done {
            // The chip takes the wakers that were left with an event
            // before it polls anyone, so there is nothing to take back.
            this.registered = None;
            return Poll::Ready(());
        }
        // The chip takes the waker of a wait for a cycle in a poll before its
        // edge too, so that it has to be left again.
        let left = this.registered.as_ref().filter(|_| !matches!(this.on, On::Edge(_)));
        if !left.is_some_and(|(_, left)| left.will_wake(context.waker())) {
            this.cancel();
            this.register(context.waker());
        }
        Poll::Pending
    }
}

impl<R> Drop for Wait<'_, R> {
    fn drop(&mut self) {
        // A wait may be dropped with its peripheral, when nothing is lent.
        let lent = |part| LoanMut::is_lent_by(part, self.cx.id);
        if self.registered.is_some() && lent(&SHARED) && lent(&BUS) {
            self.cancel();
        }
    }
}

/// A wait for an access on the chip's bus. Created by [`Cx::bus_read`] and
/// [`Cx::bus_write`].
struct BusAccess<'a, R> {
    cx: &'a Cx<R>,
    access: IoAccess,
    /// The number of the wait, from when the access is asked for until it
    /// is answered.
    wait: Option<u64>,
}

impl<R> Future for BusAccess<'_, R> {
    type Output = Result<u32, BusError>;

    fn poll(mut self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<Result<u32, BusError>> {
        let this = &mut *self;
        let Some(wait) = this.wait else {
            let wait = this.cx.with_shared(|shared| {
                shared.next_wait += 1;
                shared.next_wait
            });
            let request = WaitRequest::Access(wait, this.access, context.waker().clone());
            this.cx.with_bus(|bus| bus.wait(request));
            this.wait = Some(wait);
            return Poll::Pending;
        };
        // The chip wakes the waker the access was asked with. A poll with
        // another before then is for something else.
        match this.cx.with_bus(|bus| bus.bus_answer(wait)) {
            Some(answer) => {
                this.wait = None;
                Poll::Ready(answer)
            }
            None => Poll::Pending,
        }
    }
}

impl<R> Drop for BusAccess<'_, R> {
    /// Tell the chip that the answer is not wanted, if it is still to come.
    /// One dropped with its peripheral, when nothing is lent, needs not:
    /// that is a reset, which forgets the answers.
    fn drop(&mut self) {
        if let Some(wait) = self.wait
            && LoanMut::is_lent_by(&BUS, self.cx.id)
        {
            self.cx.with_bus(|bus| bus.wait(WaitRequest::CancelAccess(wait)));
        }
    }
}

/// The ids of async peripherals.
static NEXT_ID: AtomicU64 = AtomicU64::new(0);

type Behaviour = Pin<Box<dyn Future<Output = ()> + Send>>;

/// An async peripheral: registers of type `R`, and the function that runs
/// alongside them.
///
/// A reset puts the registers back as they were built, starts the function
/// again, and drives each pin the peripheral changed as it was before the
/// first change. So a peripheral resets with nothing of its own to write.
pub struct Async<R> {
    id: u64,
    shared: Shared<R>,
    /// `None` once the function has returned.
    behaviour: Option<Behaviour>,
    /// What the function is polled with, once a chip has handed it over.
    waker: Option<Waker>,
    /// The function has been polled.
    started: bool,
    /// See [`Async::between_edges`].
    between_edges: bool,
    /// The registers as they were built, which a reset returns to.
    initial: R,
    /// Starts the function.
    start: Box<dyn Fn(Cx<R>) -> Behaviour + Send>,
    /// Each driver the peripheral has changed, with what it drove before
    /// the first change: what it drives at power-on.
    driven: Vec<(DriverId, Drive)>,
}

impl<R: Registers + Clone> Async<R> {
    /// The registers `regs` as after reset, and the function that runs
    /// alongside them, which `behaviour` starts. A reset starts it again.
    pub fn new<F: Future<Output = ()> + Send + 'static>(
        regs: R,
        behaviour: impl Fn(Cx<R>) -> F + Send + 'static,
    ) -> Self {
        let id = NEXT_ID.fetch_add(1, Ordering::Relaxed);
        let start: Box<dyn Fn(Cx<R>) -> Behaviour + Send> =
            Box::new(move |cx| Box::pin(behaviour(cx)));
        let shared = Shared {
            regs: regs.clone(),
            writes: 0,
            deferred: None,
            written: Vec::new(),
            next_wait: 0,
        };
        Async {
            id,
            shared,
            behaviour: Some(start(Cx { id, _regs: PhantomData })),
            waker: None,
            started: false,
            between_edges: false,
            initial: regs,
            start,
            driven: Vec::new(),
        }
    }
}

impl<R> Async<R> {
    /// Have the function run also between the edges of the chip's clock, as
    /// soon as something it waits for has happened. Otherwise it runs at the
    /// next edge. One in an oscillator runs at once either way.
    ///
    /// For what hardware does with no clock, or with another than the chip's:
    /// a path that passes a level on with [`Cx::pass_on`], a detector that
    /// takes a pulse shorter than a cycle, or a shift register that a pin
    /// clocks. There the function sees the clock at the next edge already, so
    /// that it must not take in for that edge what may still change before it.
    ///
    /// It runs while its clock is stopped too, as in a chip's Stop mode. The
    /// next edge is then the one that the clock starts again with, which has no
    /// time yet.
    #[must_use]
    pub fn between_edges(mut self) -> Self {
        self.between_edges = true;
        self
    }
}

impl<R: Registers + Clone> Async<R> {
    /// Build the peripheral with other registers than it was given: a chip
    /// knows its clock only as it starts.
    ///
    /// Only before its function has run, or before the reset with which the
    /// chip starts again once its supply returns.
    pub fn rebuild(&mut self, change: impl FnOnce(&mut R)) {
        change(&mut self.initial);
        self.shared.regs = self.initial.clone();
    }
}

impl<R: Registers> Async<R> {
    /// Look at the registers from outside, as the chip does for the things
    /// that are particular to one kind of peripheral.
    pub fn regs<T>(&self, read: impl FnOnce(&R) -> T) -> T {
        read(&self.shared.regs)
    }

    /// The registers, to look at from outside.
    pub fn registers(&self) -> &R {
        &self.shared.regs
    }

    /// The registers, to change from outside, as a programmer does with what a
    /// memory holds. The function does not hear of it.
    pub fn registers_mut(&mut self) -> &mut R {
        &mut self.shared.regs
    }

    /// Do something to the peripheral, and note what each driver it
    /// changes for the first time drove before: what the driver drives at
    /// power-on, as nothing else drives a peripheral's drivers.
    fn noting<T>(&mut self, cx: &mut BusCx, act: impl FnOnce(&mut Self, &mut BusCx) -> T) -> T {
        let from = cx.effects.len();
        let result = act(self, cx);
        for effect in &cx.effects[from..] {
            if let &Effect::Drive { driver, .. } = effect
                && !self.driven.iter().any(|&(known, _)| known == driver)
            {
                self.driven.push((driver, cx.nets.drive_of(driver)));
            }
        }
        result
    }

    /// Start the function again, and drive the pins as at power-on.
    fn restart(&mut self, cx: &mut BusCx) {
        // Its waits go with it, which the chip has forgotten: nothing is
        // lent, so they do not try to take their wakers back.
        self.behaviour = None;
        // Kept for the next reset: the nets have these drives only once the
        // chip is done, so noting them anew would note those of before.
        for &(driver, drive) in &self.driven {
            cx.drive(driver, drive);
        }
        self.shared.writes = 0;
        self.shared.deferred = None;
        self.shared.written.clear();
        self.behaviour = Some((self.start)(Cx { id: self.id, _regs: PhantomData }));
        self.started = false;
    }

    /// Run the function, if it was woken.
    fn run(&mut self, cx: &mut BusCx) {
        let Some(behaviour) = self.behaviour.as_mut() else { return };
        // It starts at an edge.
        if !self.started && cx.is_stopped() {
            return;
        }
        let started = std::mem::replace(&mut self.started, true);
        if started && cx.woken() == Some(false) {
            return;
        }
        let waker = self.waker.as_ref().unwrap_or(Waker::noop());
        if started && !self.between_edges && cx.early() {
            // What the function takes in at the edge can still change. The
            // chip has taken the wakers of the waits that are over, so this
            // wait has the function run in their place.
            self.shared.next_wait += 1;
            let edge = WaitFor::Cycle(cx.cycle);
            cx.wait(WaitRequest::Wait(self.shared.next_wait, edge, waker.clone()));
            return;
        }
        let (shared, bus) = ((&raw mut self.shared).cast(), std::ptr::from_mut(cx).cast());
        let poll = LoanMut::lend(&SHARED, self.id, shared, || {
            LoanMut::lend(&BUS, self.id, bus, || {
                behaviour.as_mut().poll(&mut Context::from_waker(waker))
            })
        });
        if poll.is_ready() {
            self.behaviour = None;
        }
    }
}

impl<R: Registers> MemoryMapped for Async<R> {
    fn peek(&self, addr: u32, size: Size, cx: &PeekCx) -> Option<u32> {
        self.shared.regs.peek(addr, size, cx)
    }

    /// A read that is deferred, or that asks with [`BusCx::wake`], wakes
    /// the function's waits for writes.
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
        self.noting(cx, |this, cx| {
            let value = this.shared.regs.read(addr, size, cx);
            // Taken before `?`, so that a read that faults leaves no wake
            // behind for the next access.
            let wake = cx.take_wake();
            let value = value?;
            if cx.deferred() {
                this.shared.deferred = Some(Deferred { addr, size, write: None });
            }
            if cx.deferred() || wake {
                this.shared.wrote();
            }
            Ok(value)
        })
    }

    fn write(
        &mut self,
        addr: u32,
        size: Size,
        value: u32,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.noting(cx, |this, cx| {
            // A refused write is no write: `written()` waiters stay asleep.
            this.shared.regs.write(addr, size, value, cx)?;
            if cx.deferred() {
                this.shared.deferred = Some(Deferred { addr, size, write: Some(value) });
            }
            this.shared.wrote();
            Ok(())
        })
    }

    fn write_bit(
        &mut self,
        addr: u32,
        bit: u8,
        value: bool,
        cx: &mut BusCx,
    ) -> Result<(), PeripheralFault> {
        self.noting(cx, |this, cx| {
            this.shared.regs.write_bit(addr, bit, value, cx)?;
            if cx.take_deferred() {
                return Err(PeripheralFault::Unmodelled {
                    what: "a write of a bit that is answered later",
                });
            }
            this.shared.wrote();
            Ok(())
        })
    }
}

impl<R: Registers + Clone> Peripheral for Async<R> {
    /// Run the function, if it was woken. Where a chip keeps track, a poll
    /// for another reason finds every wait as it left it, and so does not
    /// run the function.
    fn poll(&mut self, cx: &mut BusCx) {
        self.noting(cx, Self::run);
    }

    /// No: only its waits run the function, and none is for what the
    /// peripherals share.
    ///
    /// The function and the registers see a change when they next run or
    /// are accessed.
    fn polled_when_shared_changes(&self) -> bool {
        false
    }

    /// As [`Async::between_edges`] said.
    fn runs_between_edges(&self) -> bool {
        self.between_edges
    }

    fn interrupts(&self, cycle: u64) -> u64 {
        self.shared.regs.interrupts(cycle)
    }

    fn interrupt_sources(&self, line: u32, cycle: u64) -> u32 {
        self.shared.regs.interrupt_sources(line, cycle)
    }

    fn reads_interrupt_sources(&self) -> bool {
        self.shared.regs.reads_interrupt_sources()
    }

    fn acknowledge(&mut self, vector: u32, cx: &mut BusCx) {
        self.noting(cx, |this, cx| {
            if this.shared.regs.acknowledge(vector, cx) {
                this.shared.wrote();
            }
        });
    }

    fn sleep(&mut self, mode: Option<u32>, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.noting(cx, |this, cx| {
            if this.shared.regs.sleep(mode, cx)? {
                this.shared.wrote();
            }
            Ok(())
        })
    }

    fn signal(&mut self, signal: Signal, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.noting(cx, |this, cx| {
            this.shared.regs.signal(signal, cx)?;
            this.shared.wrote();
            Ok(())
        })
    }

    fn reset_requested(&mut self, cx: &mut BusCx) -> bool {
        self.noting(cx, |this, cx| this.shared.regs.reset_requested(cx))
    }

    fn set_waker(&mut self, waker: Waker) {
        self.waker = Some(waker);
    }

    /// Put the registers as the reset leaves them (see [`Registers::reset`]),
    /// start the function again, and drive the pins as at power-on.
    fn reset(&mut self, cause: Reset, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.noting(cx, |this, cx| {
            this.restart(cx);
            this.shared.regs.reset(&this.initial, cause, cx);
        });
        Ok(())
    }

    fn reset_alone(&mut self, cx: &mut BusCx) -> Result<(), PeripheralFault> {
        self.noting(cx, |this, cx| {
            this.restart(cx);
            this.shared.regs.reset_alone(&this.initial, cx)
        })
    }
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};

    use super::*;
    use crate::peripheral::Waits;
    use crate::sim::net::{Electrical, Rails};
    use crate::sim::{Effect, Time};

    /// The component that the drivers of these tests belong to.
    const BENCH: crate::finding::ComponentId = crate::finding::ComponentId(0);

    /// A one-shot pulse generator: writing a length to its register drives
    /// its pin high for that many cycles. While a pulse is running, further
    /// writes are remembered and start the next pulse straight after.
    #[derive(Clone)]
    struct Pulse {
        out: DriverId,
        queued: Vec<u8>,
    }

    impl MemoryMapped for Pulse {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(self.queued.len() as u32)
        }

        fn write(
            &mut self,
            _: u32,
            _: Size,
            value: u32,
            _: &mut BusCx,
        ) -> Result<(), PeripheralFault> {
            self.queued.push(value as u8);
            Ok(())
        }
    }

    impl Registers for Pulse {}

    async fn pulses(cx: Cx<Pulse>) {
        let out = cx.regs(|regs| regs.out);
        loop {
            while cx.regs(|regs| regs.queued.is_empty()) {
                cx.written().await;
            }
            let length = cx.regs(|regs| regs.queued.remove(0));
            cx.drive(out, Drive::High);
            cx.clocks(u64::from(length)).await;
            cx.drive(out, Drive::Low);
        }
    }

    /// A clock, nets, and the peripheral, driven by hand the way a chip
    /// does it.
    struct Bench {
        clock: Clock,
        nets: Nets,
        net: NetId,
        pulse: Async<Pulse>,
        waits: Waits,
        /// The cycle the peripheral last asked to be polled at.
        wake: Option<u64>,
    }

    impl Bench {
        fn new() -> Self {
            let mut nets = Nets::new();
            let net = nets.add("OUT");
            let out = nets.add_driver(net, BENCH, Electrical::PLACEHOLDER);
            let pulse = Async::new(Pulse { out, queued: Vec::new() }, pulses);
            Bench {
                clock: Clock::new(1_000_000),
                nets,
                net,
                pulse,
                waits: Waits::default(),
                wake: None,
            }
        }

        fn with_cx<T>(
            &mut self,
            cycle: u64,
            act: impl FnOnce(&mut Async<Pulse>, &mut BusCx) -> T,
        ) -> T {
            let mut effects = Vec::new();
            let result = {
                let mut cx = BusCx::new(cycle, &self.nets, &self.clock, &mut effects);
                let result = act(&mut self.pulse, &mut cx);
                self.waits.poll(&mut self.pulse, &mut cx);
                self.wake = self.waits.next_cycle();
                result
            };
            for effect in effects {
                let Effect::Drive { driver, drive, time } = effect else {
                    panic!("unexpected {effect:?}")
                };
                self.nets.drive(driver, drive, time);
            }
            result
        }

        fn write(&mut self, cycle: u64, value: u8) {
            self.with_cx(cycle, |pulse, cx| pulse.write(0, Size::Byte, u32::from(value), cx))
                .unwrap();
        }

        /// Poll at every cycle the peripheral asks for, up to `until`.
        fn run(&mut self, until: u64) {
            while let Some(cycle) = self.wake.filter(|&cycle| cycle <= until) {
                self.with_cx(cycle, |_, _| ());
            }
        }

        fn history(&self) -> Vec<(u64, bool)> {
            let edges = self.nets.history(self.net).iter().skip(1);
            edges
                .map(|&(time, level)| (self.clock.edge_at_or_after(time), level == Level::High))
                .collect()
        }
    }

    #[test]
    fn an_async_peripheral_reacts_to_writes_and_counts_clock_cycles() {
        let mut bench = Bench::new();
        bench.with_cx(0, |_, _| ());
        assert_eq!(bench.wake, None, "waiting for a write: nothing to poll for");

        bench.write(10, 5);
        assert_eq!(bench.wake, Some(15));
        // Two more while the first is running.
        bench.write(12, 3);
        bench.write(13, 2);
        assert_eq!(bench.with_cx(14, |pulse, cx| pulse.read(0, Size::Byte, cx)).unwrap(), 2);
        bench.run(100);

        // The pulses follow each other without a gap: low and high again at
        // the same instant leave no trace on the net.
        assert_eq!(bench.history(), [(10, true), (20, false)]);
        assert_eq!(bench.wake, None);
    }

    #[test]
    fn waits_are_in_cycles_whatever_the_clock_frequency() {
        let mut bench = Bench::new();
        bench.write(10, 4);
        // The clock slows down to a quarter at cycle 12, half way through.
        bench.clock.set_frequency(12, 250_000);
        bench.run(100);
        assert_eq!(bench.history(), [(10, true), (14, false)]);
        let times: Vec<Time> =
            bench.nets.history(bench.net).iter().map(|&(time, _)| time).collect();
        assert_eq!(times, [Time::ZERO, Time::from_us(10), Time::from_us(12 + 2 * 4)]);
    }

    #[test]
    #[should_panic(expected = "only works while its function runs")]
    fn the_context_cannot_be_used_outside_the_function() {
        let cx = Arc::new(Mutex::new(None));
        let kept = cx.clone();
        let _pulse = Async::new(0u8, move |handle: Cx<u8>| {
            *kept.lock().unwrap() = Some(handle);
            async {}
        });
        cx.lock().unwrap().take().unwrap().now();
    }

    /// One peripheral's function cannot reach another's registers through
    /// a context it got hold of.
    #[test]
    #[should_panic(expected = "only works in its own function")]
    fn the_context_works_only_in_its_own_function() {
        let theirs = Arc::new(Mutex::new(None));
        let kept = theirs.clone();
        let _first = Async::new(1u8, move |cx: Cx<u8>| {
            *kept.lock().unwrap() = Some(cx);
            async {}
        });
        let mut second = Async::new(2u8, move |_| {
            let theirs = theirs.clone();
            async move {
                let theirs = theirs.lock().unwrap().take().unwrap();
                theirs.regs(|regs| *regs = 0);
            }
        });
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        second.poll(&mut BusCx::new(0, &nets, &clock, &mut effects));
    }

    /// A function can use its registers and drive pins while it looks at
    /// the nets, as a receiver that compares the line with its state does.
    #[test]
    fn the_nets_can_be_looked_at_while_using_the_rest() {
        let mut nets = Nets::new();
        let net = nets.add("OUT");
        let out = nets.add_driver(net, BENCH, Electrical::PLACEHOLDER);
        let mut peripheral = Async::new(0u8, move |cx: Cx<u8>| async move {
            cx.nets(|nets, _| {
                cx.regs(|regs| *regs = nets.changes(net) as u8 + 1);
                cx.drive(out, Drive::High);
            });
        });
        let (clock, mut effects) = (Clock::new(1_000_000), Vec::new());
        peripheral.poll(&mut BusCx::new(0, &nets, &clock, &mut effects));
        assert_eq!(peripheral.regs(|regs| *regs), 1);
        assert_eq!(effects, [Effect::Drive { driver: out, drive: Drive::High, time: Time::ZERO }]);
    }

    /// What a register access does with the registers and its `BusCx`,
    /// the function can do too.
    #[test]
    fn the_function_can_use_the_registers_as_an_access_does() {
        let mut peripheral = Async::new(0u8, |cx: Cx<u8>| async move {
            cx.access(|regs, bus| *regs = bus.cycle as u8);
        });
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        peripheral.poll(&mut BusCx::new(7, &nets, &clock, &mut effects));
        assert_eq!(peripheral.regs(|regs| *regs), 7);
    }

    /// Using the registers inside a use of them would borrow them mutably
    /// twice.
    #[test]
    #[should_panic(expected = "not while it is already in use")]
    fn the_registers_cannot_be_used_inside_a_use_of_them() {
        let mut peripheral = Async::new(0u8, |cx: Cx<u8>| async move {
            cx.regs(|regs| *regs = cx.regs(|again| *again));
        });
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        peripheral.poll(&mut BusCx::new(0, &nets, &clock, &mut effects));
    }

    /// Polled by hand, a peripheral leaves its waits with the `BusCx` as
    /// it does in a chip. `Waits` keeps them, drops one that its function
    /// gave up, and forgets one whose cycle has come or whose net has
    /// changed.
    #[test]
    fn the_waits_of_a_peripheral_polled_by_hand_are_kept_track_of() {
        let mut nets = Nets::new();
        let (first_net, second_net) = (nets.add("A"), nets.add("B"));
        let driver = nets.add_driver(second_net, BENCH, Electrical::PLACEHOLDER);
        let mut peripheral = Async::new(0u8, move |cx: Cx<u8>| async move {
            crate::sim::first([cx.until(10), cx.changed(first_net)]).await;
            crate::sim::first([cx.until(30), cx.changed(second_net)]).await;
            cx.until(40).await;
        });
        let (clock, mut waits) = (Clock::new(1_000_000), Waits::default());
        let mut poll = |cycle: u64, nets: &Nets| {
            waits.poll(&mut peripheral, &mut BusCx::new(cycle, nets, &clock, &mut Vec::new()));
            (waits.next_cycle(), waits.nets())
        };
        assert_eq!(poll(0, &nets), (Some(10), vec![first_net]));
        assert_eq!(poll(5, &nets), (Some(10), vec![first_net]), "nothing has happened");
        assert_eq!(poll(10, &nets), (Some(30), vec![second_net]), "the wait for A is given up");
        nets.drive(driver, Drive::High, Time::from_us(12));
        assert_eq!(poll(12, &nets), (Some(40), vec![]), "and so is the one for cycle 30");
        assert_eq!(poll(40, &nets), (None, vec![]));
    }

    /// A peripheral that waits for a net to cross a voltage carries on when
    /// it does, not when the net's level changes without crossing it: a
    /// pull-up loaded to 4 V reads low, but is still above 2 V.
    #[test]
    fn a_peripheral_waits_for_a_net_to_cross_a_voltage() {
        let mut nets = Nets::new();
        let rails = Rails { vcc: nets.add("VCC"), gnd: nets.add("GND") };
        nets.add_source(rails.vcc, rails.gnd, 5.0);
        let net = nets.add("NET");
        let mut through = |electrical| nets.add_driver_on(net, BENCH, rails, electrical);
        let pull_up = through(Electrical { pull_up: 10_000.0, ..Electrical::PLACEHOLDER });
        let weak = through(Electrical { low: 40_000.0, ..Electrical::PLACEHOLDER });
        let strong = through(Electrical { low: 2_500.0, ..Electrical::PLACEHOLDER });
        nets.drive(pull_up, Drive::PullUp, Time::ZERO);
        let crossing = nets.add_crossing(net, rails.gnd, 2.0, Time::ZERO);
        // The registers keep the reading it carried on with, as in a VCD.
        let mut peripheral = Async::new(0u8, move |cx: Cx<u8>| async move {
            let level = cx.crossed(crossing).await;
            cx.regs(|regs| *regs = level.vcd() as u8);
            cx.until(100).await;
        });
        let (clock, mut waits) = (Clock::new(1_000_000), Waits::default());
        let mut poll = |cycle: u64, nets: &Nets| {
            waits.poll(&mut peripheral, &mut BusCx::new(cycle, nets, &clock, &mut Vec::new()));
            (peripheral.regs(|regs| *regs), waits.nets())
        };
        assert_eq!(poll(0, &nets), (0, vec![net]));
        nets.drive(weak, Drive::Low, Time::from_us(10));
        assert_eq!(nets.level(net), Level::Low);
        assert_eq!(poll(10, &nets), (0, vec![net]), "still above 2 V");
        nets.drive(strong, Drive::Low, Time::from_us(20));
        assert_eq!(poll(20, &nets), (b'0', vec![]));
    }

    #[test]
    fn the_waits_for_a_clock_change_of_a_peripheral_polled_by_hand_are_kept_track_of() {
        let nets = Nets::new();
        let mut peripheral = Async::new(0u8, |cx: Cx<u8>| async move {
            crate::sim::first([cx.clock_changed(), cx.until(3)]).await;
            cx.until(10).await;
            cx.clock_changed().await;
            cx.until(20).await;
        });
        let (mut clock, mut waits) = (Clock::new(1_000_000), Waits::default());
        let mut poll = |cycle: u64, clock: &Clock| {
            waits.poll(&mut peripheral, &mut BusCx::new(cycle, &nets, clock, &mut Vec::new()));
            (waits.waits_for_clock(), waits.next_cycle())
        };
        assert_eq!(poll(0, &clock), (true, Some(3)));
        assert_eq!(poll(3, &clock), (false, Some(10)), "the wait for the clock is given up");
        assert_eq!(poll(10, &clock), (true, None));
        clock.set_frequency(12, 2_000_000);
        assert_eq!(poll(12, &clock), (false, Some(20)), "the clock has changed");
    }

    #[test]
    fn a_peripheral_polled_by_hand_hears_of_two_clock_changes_from_one_edge() {
        let nets = Nets::new();
        let mut peripheral = Async::new(0u8, |cx: Cx<u8>| async move {
            cx.clock_changed().await;
            cx.clock_changed().await;
            cx.until(20).await;
        });
        let (mut clock, mut waits) = (Clock::new(1_000_000), Waits::default());
        let mut poll = |cycle: u64, clock: &Clock| {
            waits.poll(&mut peripheral, &mut BusCx::new(cycle, &nets, clock, &mut Vec::new()));
            (waits.waits_for_clock(), waits.next_cycle())
        };
        assert_eq!(poll(0, &clock), (true, None));
        clock.set_frequency(5, 2_000_000);
        assert_eq!(poll(5, &clock), (true, None), "it waits for the second");
        clock.set_frequency(5, 4_000_000);
        assert_eq!(poll(5, &clock), (false, Some(20)), "the clock has changed again");
    }

    #[test]
    fn the_waits_for_leaving_reset_of_a_peripheral_polled_by_hand_are_kept_track_of() {
        let (nets, clock) = (Nets::new(), Clock::new(1_000_000));
        let mut peripheral = Async::new(0u8, |cx: Cx<u8>| async move {
            crate::sim::first([cx.running(), cx.until(3)]).await;
            cx.until(10).await;
            cx.running().await;
            cx.until(20).await;
        });
        let mut waits = Waits::default();
        let mut poll = |cycle: u64, running_since: Option<u64>| {
            let mut effects = Vec::new();
            let cx = BusCx::new(cycle, &nets, &clock, &mut effects);
            waits.poll(&mut peripheral, &mut cx.with_running_since(running_since));
            (waits.waits_for_running(), waits.next_cycle())
        };
        assert_eq!(poll(0, None), (true, Some(3)));
        assert_eq!(poll(3, None), (false, Some(10)), "the wait for leaving reset is given up");
        assert_eq!(poll(10, None), (true, None));
        assert_eq!(poll(12, Some(12)), (false, Some(20)), "the chip has left reset");
    }

    #[test]
    fn the_waits_for_a_wave_of_a_peripheral_polled_by_hand_are_kept_track_of() {
        let mut nets = Nets::new();
        let net = nets.add("CLK");
        let driver = nets.add_driver(net, BENCH, Electrical::PLACEHOLDER);
        let mut peripheral = Async::new(0u8, move |cx: Cx<u8>| async move {
            crate::sim::first([cx.wave_changed(net), cx.until(3)]).await;
            cx.until(10).await;
            cx.wave_changed(net).await;
            cx.until(20).await;
        });
        let (clock, mut waits) = (Clock::new(1_000_000), Waits::default());
        let mut poll = |cycle: u64, nets: &Nets| {
            waits.poll(&mut peripheral, &mut BusCx::new(cycle, nets, &clock, &mut Vec::new()));
            (waits.waves(), waits.next_cycle())
        };
        assert_eq!(poll(0, &nets), (vec![net], Some(3)));
        assert_eq!(poll(1, &nets), (vec![net], Some(3)), "nothing has happened");
        assert_eq!(poll(3, &nets), (vec![], Some(10)), "the wait for the wave is given up");
        assert_eq!(poll(10, &nets), (vec![net], None));
        nets.drive(driver, Drive::High, Time::from_us(12));
        assert_eq!(poll(12, &nets), (vec![], Some(20)), "the wave has changed");
    }

    /// Registers that refuse every write, and count how often their
    /// function saw one.
    #[derive(Clone, Default)]
    struct ReadOnly {
        seen: u32,
    }

    impl MemoryMapped for ReadOnly {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(self.seen)
        }

        fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
            Err(PeripheralFault::Unmodelled { what: "a read-only register" })
        }
    }

    impl Registers for ReadOnly {}

    #[test]
    fn a_refused_write_does_not_wake_a_wait_for_writes() {
        let mut peripheral = Async::new(ReadOnly::default(), |cx: Cx<ReadOnly>| async move {
            loop {
                cx.written().await;
                cx.regs(|regs| regs.seen += 1);
            }
        });
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
        peripheral.poll(&mut cx);
        assert!(peripheral.write(0, Size::Word, 1, &mut cx).is_err());
        peripheral.poll(&mut cx);
        assert_eq!(peripheral.read(0, Size::Word, &mut cx), Ok(0));
    }

    /// A register whose bits toggle when written with 1, as an AVR's PINx
    /// does.
    #[derive(Clone)]
    struct Toggle(u8);

    impl MemoryMapped for Toggle {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(u32::from(self.0))
        }

        fn write(
            &mut self,
            _: u32,
            _: Size,
            value: u32,
            _: &mut BusCx,
        ) -> Result<(), PeripheralFault> {
            self.0 ^= value as u8;
            Ok(())
        }

        fn write_bit(
            &mut self,
            _: u32,
            bit: u8,
            value: bool,
            _: &mut BusCx,
        ) -> Result<(), PeripheralFault> {
            self.0 ^= u8::from(value) << bit;
            Ok(())
        }
    }

    impl Registers for Toggle {}

    /// Reading the byte and writing it back would toggle every bit that is
    /// set, so such registers say themselves what a bit write does. It
    /// counts as a write.
    #[test]
    fn a_bit_write_goes_to_the_registers_and_wakes_a_wait_for_writes() {
        let mut peripheral = Async::new(Toggle(0b0101), |cx: Cx<Toggle>| async move {
            cx.written().await;
            cx.regs(|regs| regs.0 |= 0x80);
        });
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
        peripheral.poll(&mut cx);
        peripheral.write_bit(0, 1, true, &mut cx).unwrap();
        assert_eq!(peripheral.read(0, Size::Byte, &mut cx), Ok(0b0111));
        peripheral.poll(&mut cx);
        assert_eq!(peripheral.read(0, Size::Byte, &mut cx), Ok(0b1000_0111));
    }

    /// A register whose reads set off something in the function.
    #[derive(Clone, Default)]
    struct Handshake {
        reads: u32,
        seen: u32,
    }

    impl MemoryMapped for Handshake {
        fn read(&mut self, addr: u32, _: Size, cx: &mut BusCx) -> Result<u32, PeripheralFault> {
            if addr == 0 {
                self.reads += 1;
                cx.wake();
            }
            Ok(self.seen)
        }

        fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
            Ok(())
        }
    }

    impl Registers for Handshake {}

    /// A read that asks to wake the function wakes its waits for writes,
    /// and other reads do not.
    #[test]
    fn a_read_can_wake_the_function() {
        let mut peripheral = Async::new(Handshake::default(), |cx: Cx<Handshake>| async move {
            loop {
                cx.written().await;
                cx.regs(|regs| regs.seen = regs.reads);
            }
        });
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
        peripheral.poll(&mut cx);
        assert_eq!(peripheral.read(1, Size::Byte, &mut cx), Ok(0));
        peripheral.poll(&mut cx);
        assert_eq!(peripheral.read(1, Size::Byte, &mut cx), Ok(0), "not woken");
        assert_eq!(peripheral.read(0, Size::Byte, &mut cx), Ok(0));
        peripheral.poll(&mut cx);
        assert_eq!(peripheral.read(1, Size::Byte, &mut cx), Ok(1), "woken");
    }

    /// A flag that the handler of vector 3 clears, and how often the
    /// function saw a write.
    #[derive(Clone, Default)]
    struct Flag {
        set: bool,
        seen: u32,
    }

    impl MemoryMapped for Flag {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(self.seen)
        }

        fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
            self.set = true;
            Ok(())
        }
    }

    impl Registers for Flag {
        fn acknowledge(&mut self, vector: u32, _: &mut BusCx) -> bool {
            vector == 3 && std::mem::take(&mut self.set)
        }
    }

    /// Entering a handler can clear a flag, which the function may wait
    /// for as it does for a write. An entry that changes nothing, such as
    /// one for another peripheral's vector, does not wake it.
    #[test]
    fn a_handler_entry_wakes_a_wait_for_writes_only_if_it_changes_a_register() {
        let mut peripheral = Async::new(Flag::default(), |cx: Cx<Flag>| async move {
            loop {
                cx.written().await;
                cx.regs(|regs| regs.seen += 1);
            }
        });
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
        let seen = |peripheral: &mut Async<Flag>, cx: &mut BusCx| {
            peripheral.poll(cx);
            peripheral.read(0, Size::Word, cx).unwrap()
        };
        assert_eq!(seen(&mut peripheral, &mut cx), 0);
        peripheral.write(0, Size::Word, 1, &mut cx).unwrap();
        assert_eq!(seen(&mut peripheral, &mut cx), 1);
        peripheral.acknowledge(4, &mut cx);
        assert_eq!(seen(&mut peripheral, &mut cx), 1, "another vector");
        peripheral.acknowledge(3, &mut cx);
        assert_eq!(seen(&mut peripheral, &mut cx), 2, "the flag was cleared");
        peripheral.acknowledge(3, &mut cx);
        assert_eq!(seen(&mut peripheral, &mut cx), 2, "nothing left to clear");
    }

    /// The sleep mode as the registers heard it, and how often the function
    /// saw a write.
    #[derive(Clone, Default)]
    struct Asleep {
        mode: Option<u32>,
        seen: u32,
    }

    impl MemoryMapped for Asleep {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(self.seen)
        }

        fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
            Ok(())
        }
    }

    impl Registers for Asleep {
        fn sleep(&mut self, mode: Option<u32>, _: &mut BusCx) -> Result<bool, PeripheralFault> {
            if mode == Some(0) {
                return Err(PeripheralFault::Unmodelled { what: "mode 0" });
            }
            Ok(std::mem::replace(&mut self.mode, mode) != mode)
        }
    }

    /// Going to sleep or waking can change a register, which the function
    /// may wait for as it does for a write. One that changes nothing does
    /// not wake it.
    #[test]
    fn sleeping_wakes_a_wait_for_writes_only_if_it_changes_a_register() {
        let mut peripheral = Async::new(Asleep::default(), |cx: Cx<Asleep>| async move {
            loop {
                cx.written().await;
                cx.regs(|regs| regs.seen += 1);
            }
        });
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
        let seen = |peripheral: &mut Async<Asleep>, cx: &mut BusCx| {
            peripheral.poll(cx);
            peripheral.read(0, Size::Word, cx).unwrap()
        };
        assert_eq!(seen(&mut peripheral, &mut cx), 0);
        assert_eq!(peripheral.sleep(Some(1), &mut cx), Ok(()));
        assert_eq!(seen(&mut peripheral, &mut cx), 1, "asleep");
        assert_eq!(peripheral.sleep(Some(1), &mut cx), Ok(()));
        assert_eq!(seen(&mut peripheral, &mut cx), 1, "no change");
        assert_eq!(peripheral.sleep(None, &mut cx), Ok(()));
        assert_eq!(seen(&mut peripheral, &mut cx), 2, "awake");
        let refused = Err(PeripheralFault::Unmodelled { what: "mode 0" });
        assert_eq!(peripheral.sleep(Some(0), &mut cx), refused);
    }

    /// Registers that keep the last signal, and refuse signal 0. They read as
    /// how often the function saw a write.
    #[derive(Clone, Default)]
    struct Signalled {
        last: Option<Signal>,
        seen: u32,
    }

    impl MemoryMapped for Signalled {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(self.seen)
        }

        fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
            Ok(())
        }
    }

    impl Registers for Signalled {
        fn signal(&mut self, signal: Signal, _: &mut BusCx) -> Result<(), PeripheralFault> {
            if signal.number == 0 {
                return Err(PeripheralFault::Unmodelled { what: "signal 0" });
            }
            self.last = Some(signal);
            Ok(())
        }
    }

    #[test]
    fn a_signal_reaches_the_registers_and_wakes_a_wait_for_writes() {
        let mut peripheral = Async::new(Signalled::default(), |cx: Cx<Signalled>| async move {
            loop {
                cx.written().await;
                cx.regs(|regs| regs.seen += 1);
            }
        });
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
        peripheral.poll(&mut cx);
        let signal = Signal { number: 1, data: [2, 3] };
        assert_eq!(peripheral.signal(signal, &mut cx), Ok(()));
        peripheral.poll(&mut cx);
        assert_eq!(peripheral.regs(|regs| (regs.last, regs.seen)), (Some(signal), 1));
        let refused = Err(PeripheralFault::Unmodelled { what: "signal 0" });
        assert_eq!(peripheral.signal(Signal { number: 0, data: [0; 2] }, &mut cx), refused);
    }

    impl MemoryMapped for u8 {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(u32::from(*self))
        }

        fn write(
            &mut self,
            _: u32,
            _: Size,
            value: u32,
            _: &mut BusCx,
        ) -> Result<(), PeripheralFault> {
            *self = value as u8;
            Ok(())
        }
    }

    impl Registers for u8 {}

    /// Registers that drive a pin of their own when written, as a USART
    /// takes its pin when it is enabled.
    #[derive(Clone)]
    struct Enable {
        pin: DriverId,
        on: bool,
    }

    impl MemoryMapped for Enable {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(u32::from(self.on))
        }

        fn write(
            &mut self,
            _: u32,
            _: Size,
            value: u32,
            cx: &mut BusCx,
        ) -> Result<(), PeripheralFault> {
            self.on = value != 0;
            cx.drive(self.pin, if self.on { Drive::High } else { Drive::HighZ });
            Ok(())
        }
    }

    impl Registers for Enable {}

    /// A reset puts the registers back as they were built, and the function
    /// starts again from its beginning.
    #[test]
    fn a_reset_puts_the_registers_back_and_starts_the_function_again() {
        let mut nets = Nets::new();
        let net = nets.add("EN");
        let pin = nets.add_driver(net, BENCH, Electrical::PLACEHOLDER);
        let starts = Arc::new(Mutex::new(0));
        let counted = starts.clone();
        let mut peripheral = Async::new(Enable { pin, on: false }, move |cx: Cx<Enable>| {
            *counted.lock().unwrap() += 1;
            async move { cx.written().await }
        });
        let (clock, mut effects) = (Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
        peripheral.poll(&mut cx);
        peripheral.write(0, Size::Byte, 1, &mut cx).unwrap();
        assert!(peripheral.regs(|regs| regs.on));
        assert_eq!(peripheral.reset(Reset::External, &mut cx), Ok(()));
        assert!(!peripheral.regs(|regs| regs.on));
        peripheral.poll(&mut cx);
        assert_eq!(*starts.lock().unwrap(), 2);
    }

    /// Registers that keep a bit across resets other than power-on.
    #[derive(Clone)]
    struct Kept {
        kept: bool,
    }

    impl MemoryMapped for Kept {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(u32::from(self.kept))
        }

        fn write(
            &mut self,
            _: u32,
            _: Size,
            value: u32,
            _: &mut BusCx,
        ) -> Result<(), PeripheralFault> {
            self.kept = value != 0;
            Ok(())
        }
    }

    impl Registers for Kept {
        fn reset(&mut self, initial: &Self, cause: Reset, _: &mut BusCx) {
            if cause == Reset::PowerOn {
                self.clone_from(initial);
            }
        }
    }

    /// Registers may keep what a reset leaves alone, and the function
    /// starts again all the same.
    #[test]
    fn registers_may_keep_what_a_reset_leaves_alone() {
        let nets = Nets::new();
        let starts = Arc::new(Mutex::new(0));
        let counted = starts.clone();
        let mut peripheral = Async::new(Kept { kept: false }, move |cx: Cx<Kept>| {
            *counted.lock().unwrap() += 1;
            async move { cx.written().await }
        });
        let (clock, mut effects) = (Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
        peripheral.poll(&mut cx);
        peripheral.write(0, Size::Byte, 1, &mut cx).unwrap();
        assert_eq!(peripheral.reset(Reset::External, &mut cx), Ok(()));
        assert!(peripheral.regs(|regs| regs.kept));
        peripheral.poll(&mut cx);
        assert_eq!(*starts.lock().unwrap(), 2);
        assert_eq!(peripheral.reset(Reset::PowerOn, &mut cx), Ok(()));
        assert!(!peripheral.regs(|regs| regs.kept));
    }

    /// A reset drives each pin that the peripheral changed as it was before
    /// the first change, whether the function changed it or a register
    /// write: as at power-on, where a pull may have been set up. Pins it
    /// never changed are left alone.
    #[test]
    fn a_reset_drives_the_pins_as_at_power_on() {
        let mut nets = Nets::new();
        let (out, pin, other) = (nets.add("OUT"), nets.add("EN"), nets.add("OTHER"));
        let (out, pin, _other) = (
            nets.add_driver(out, BENCH, Electrical::PLACEHOLDER),
            nets.add_driver(pin, BENCH, Electrical::PLACEHOLDER),
            nets.add_driver(other, BENCH, Electrical::PLACEHOLDER),
        );
        nets.drive(out, Drive::PullUp, Time::ZERO);
        let mut peripheral =
            Async::new(Enable { pin, on: false }, move |cx: Cx<Enable>| async move {
                cx.drive(out, Drive::Low);
                cx.drive(out, Drive::High);
                std::future::pending::<()>().await;
            });
        let (clock, mut effects) = (Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
        peripheral.poll(&mut cx);
        peripheral.write(0, Size::Byte, 1, &mut cx).unwrap();
        cx.effects.clear();
        assert_eq!(peripheral.reset(Reset::External, &mut cx), Ok(()));
        let at = Time::ZERO;
        let restored = [
            Effect::Drive { driver: out, drive: Drive::PullUp, time: at },
            Effect::Drive { driver: pin, drive: Drive::HighZ, time: at },
        ];
        assert_eq!(effects, restored);
    }

    /// Also when the function drives a pin as it starts, in the same instant as
    /// the reset before.
    #[test]
    fn a_second_reset_drives_the_pins_as_at_power_on_too() {
        let mut nets = Nets::new();
        let (net, en) = (nets.add("OUT"), nets.add("EN"));
        let out = nets.add_driver(net, BENCH, Electrical::PLACEHOLDER);
        let pin = nets.add_driver(en, BENCH, Electrical::PLACEHOLDER);
        nets.drive(out, Drive::PullUp, Time::ZERO);
        let mut peripheral =
            Async::new(Enable { pin, on: false }, move |cx: Cx<Enable>| async move {
                cx.drive(out, Drive::Low);
                std::future::pending::<()>().await;
            });
        let clock = Clock::new(1_000_000);
        for cycle in 0..3 {
            let mut effects = Vec::new();
            let mut cx = BusCx::new(cycle, &nets, &clock, &mut effects);
            if cycle > 0 {
                peripheral.reset(Reset::External, &mut cx).unwrap();
                let restored = &cx.effects[0];
                assert!(
                    matches!(restored, Effect::Drive { drive: Drive::PullUp, .. }),
                    "{restored:?}"
                );
            }
            peripheral.poll(&mut cx);
            for effect in effects {
                let Effect::Drive { driver, drive, time } = effect else { panic!("{effect:?}") };
                nets.drive(driver, drive, time);
            }
        }
    }

    /// Registers that say nothing else ask for nothing: no interrupt, no
    /// change on a handler entry or on sleep, no reset.
    #[test]
    fn registers_ask_for_nothing_by_default() {
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(5, &nets, &clock, &mut effects);
        let mut regs = 0u8;
        assert_eq!(Registers::interrupts(&regs, 5), 0);
        assert!(!Registers::acknowledge(&mut regs, 1, &mut cx));
        assert_eq!(Registers::sleep(&mut regs, Some(0), &mut cx), Ok(false));
        assert!(!Registers::reset_requested(&mut regs, &mut cx));
        let unexpected = PeripheralFault::Unmodelled { what: "a signal from the core" };
        let signal = Signal { number: 0, data: [0; 2] };
        assert_eq!(Registers::signal(&mut regs, signal, &mut cx), Err(unexpected));
        let mut peripheral = Async::new(0u8, |_: Cx<u8>| async {});
        assert_eq!(peripheral.interrupts(5), 0);
        assert!(!peripheral.reset_requested(&mut cx));
    }

    /// Registers that do not say how a reset of the peripheral alone leaves
    /// them stop the machine on one.
    #[test]
    fn a_reset_alone_is_not_modelled_by_default() {
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(5, &nets, &clock, &mut effects);
        let mut peripheral = Async::new(0u8, |_: Cx<u8>| async {});
        let unmodelled = PeripheralFault::Unmodelled { what: "a reset of it alone" };
        assert_eq!(peripheral.reset_alone(&mut cx), Err(unmodelled));
    }

    /// Registers that request an interrupt from cycle 3, can tell a read
    /// ahead, and take a reset request.
    #[derive(Clone)]
    struct Talkative;

    impl MemoryMapped for Talkative {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(42)
        }

        fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
            Ok(())
        }

        fn peek(&self, _: u32, _: Size, _: &PeekCx) -> Option<u32> {
            Some(42)
        }
    }

    impl Registers for Talkative {
        fn interrupts(&self, cycle: u64) -> u64 {
            if cycle >= 3 { 0b100 } else { 0 }
        }

        fn reset_requested(&mut self, _: &mut BusCx) -> bool {
            true
        }
    }

    #[test]
    fn an_async_peripheral_passes_on_what_its_registers_say() {
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        let mut peripheral = Async::new(Talkative, |_: Cx<Talkative>| async {});
        assert_eq!(peripheral.interrupts(2), 0);
        assert_eq!(peripheral.interrupts(3), 0b100);
        let shared = ();
        assert_eq!(peripheral.peek(0, Size::Word, &PeekCx::new(5, &shared)), Some(42));
        assert!(peripheral.reset_requested(&mut BusCx::new(5, &nets, &clock, &mut effects)));
    }

    /// What the function was told about resets.
    #[derive(Clone, Default)]
    struct Seen {
        last_reset: Option<(Reset, u64)>,
        running_since: Option<u64>,
        powered_at: Time,
    }

    impl MemoryMapped for Seen {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, PeripheralFault> {
            Ok(0)
        }

        fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), PeripheralFault> {
            Ok(())
        }
    }

    impl Registers for Seen {}

    /// The function learns from its context what the chip tells the
    /// registers, and reports findings through it.
    #[test]
    fn the_function_sees_the_resets_and_reports_findings() {
        let (mut nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        let net = nets.add("IN");
        let finding = Finding::floating_input(net, Time::from_us(7), "a pin");
        let mut peripheral = Async::new(Seen::default(), move |cx: Cx<Seen>| async move {
            let (last_reset, running_since) = (cx.last_reset(), cx.running_since());
            let powered_at = cx.powered_at();
            cx.regs(|seen| *seen = Seen { last_reset, running_since, powered_at });
            cx.report(finding);
        });
        let mut cx = BusCx::new(7, &nets, &clock, &mut effects)
            .with_last_reset(Some((Reset::Software, 4)))
            .with_running_since(Some(4));
        // The supply returned at the chip's edge 2.
        cx.powered = 2;
        Waits::default().poll(&mut peripheral, &mut cx);
        let seen = peripheral.regs(Seen::clone);
        assert_eq!(seen.last_reset, Some((Reset::Software, 4)));
        assert_eq!(seen.running_since, Some(4));
        assert_eq!(seen.powered_at, Time::from_us(2));
        assert_eq!(effects, [Effect::Finding(finding)]);
    }

    /// Giving up one wait for writes leaves the others, even one that was
    /// left first.
    #[test]
    fn giving_up_a_wait_for_writes_leaves_the_others() {
        let (nets, clock) = (Nets::new(), Clock::new(1_000_000));
        let woke = Arc::new(Mutex::new(Vec::new()));
        let log = woke.clone();
        let mut peripheral = Async::new(0u8, move |cx: Cx<u8>| {
            let log = log.clone();
            async move {
                let waits = async {
                    cx.written().await;
                    log.lock().unwrap().push(cx.now());
                };
                let gives_up = async {
                    crate::sim::first([cx.written(), cx.clocks(3)]).await;
                };
                crate::sim::join(waits, gives_up).await;
            }
        });
        let mut waits = Waits::default();
        for cycle in [0, 3] {
            waits.poll(&mut peripheral, &mut BusCx::new(cycle, &nets, &clock, &mut Vec::new()));
        }
        let mut effects = Vec::new();
        let mut cx = BusCx::new(8, &nets, &clock, &mut effects);
        peripheral.write(0, Size::Byte, 1, &mut cx).unwrap();
        waits.poll(&mut peripheral, &mut cx);
        assert_eq!(*woke.lock().unwrap(), [8]);
    }

    #[test]
    fn a_wait_for_writes_that_is_given_up_leaves_nothing_behind() {
        let (nets, clock) = (Nets::new(), Clock::new(1_000_000));
        let mut peripheral = Async::new(0u8, |cx: Cx<u8>| async move {
            crate::sim::first([cx.written(), cx.clocks(3)]).await;
        });
        let mut waits = Waits::default();
        for cycle in [0, 3] {
            waits.poll(&mut peripheral, &mut BusCx::new(cycle, &nets, &clock, &mut Vec::new()));
        }
        assert!(peripheral.shared.written.is_empty());
    }

    /// Giving up a wait for a cycle takes back that wait and no other.
    #[test]
    fn giving_up_a_wait_for_a_cycle_leaves_the_others() {
        let (nets, clock) = (Nets::new(), Clock::new(1_000_000));
        let mut peripheral = Async::new(0u8, |cx: Cx<u8>| async move {
            let waits = cx.until(10);
            let gives_up = async {
                crate::sim::first([cx.until(20), cx.written()]).await;
            };
            crate::sim::join(waits, gives_up).await;
        });
        let mut waits = Waits::default();
        waits.poll(&mut peripheral, &mut BusCx::new(0, &nets, &clock, &mut Vec::new()));
        assert_eq!(waits.next_cycle(), Some(10));
        let mut effects = Vec::new();
        let mut cx = BusCx::new(5, &nets, &clock, &mut effects);
        peripheral.write(0, Size::Byte, 1, &mut cx).unwrap();
        waits.poll(&mut peripheral, &mut cx);
        assert_eq!(waits.next_cycle(), Some(10), "the wait for cycle 20 is given up");
    }

    /// The times that a function saw, through [`AsyncCx`].
    type Times = Arc<Mutex<Vec<Time>>>;

    /// An async peripheral whose function `behaviour` gets its context and
    /// somewhere to keep the times it sees.
    fn seeing<F: Future<Output = ()> + Send + 'static>(
        behaviour: impl Fn(Cx<u8>, Times) -> F + Send + 'static,
    ) -> (Async<u8>, Times) {
        let times = Times::default();
        let kept = times.clone();
        (Async::new(0u8, move |cx| behaviour(cx, kept.clone())), times)
    }

    /// Through [`AsyncCx`], the function counts in time: now is the time of
    /// the edge being processed, and a wait for a time ends at the first
    /// edge at or after it.
    #[test]
    fn a_peripherals_async_context_counts_time_at_the_edges_of_its_clock() {
        let (mut peripheral, times) = seeing(|cx, times| async move {
            AsyncCx::until(&cx, Time::from_ns(2_500)).await;
            times.lock().unwrap().push(AsyncCx::now(&cx));
            AsyncCx::delay(&cx, Time::from_us(2)).await;
            times.lock().unwrap().push(AsyncCx::now(&cx));
        });
        let (nets, clock, mut waits) = (Nets::new(), Clock::new(1_000_000), Waits::default());
        let mut poll = |cycle: u64| {
            waits.poll(&mut peripheral, &mut BusCx::new(cycle, &nets, &clock, &mut Vec::new()));
            waits.next_cycle()
        };
        assert_eq!(poll(0), Some(3), "2.5 µs is between the edges at 2 µs and 3 µs");
        assert_eq!(poll(3), Some(5));
        assert_eq!(poll(5), None);
        assert_eq!(*times.lock().unwrap(), [Time::from_us(3), Time::from_us(5)]);
    }

    /// A change of the clock's frequency moves its edges, and a wait for a
    /// time follows them.
    #[test]
    fn a_peripherals_wait_for_a_time_follows_a_change_of_its_clock() {
        let (mut peripheral, times) = seeing(|cx, times| async move {
            AsyncCx::until(&cx, Time::from_us(10)).await;
            times.lock().unwrap().push(AsyncCx::now(&cx));
        });
        let (nets, mut clock, mut waits) = (Nets::new(), Clock::new(1_000_000), Waits::default());
        let mut poll = |cycle: u64, clock: &Clock| {
            waits.poll(&mut peripheral, &mut BusCx::new(cycle, &nets, clock, &mut Vec::new()));
            (waits.next_cycle(), waits.waits_for_clock())
        };
        assert_eq!(poll(0, &clock), (Some(10), true));
        // From the edge at 4 µs, the edges are 0.5 µs apart: 12 more to 10 µs.
        clock.set_frequency(4, 2_000_000);
        assert_eq!(poll(4, &clock), (Some(16), true));
        assert_eq!(poll(16, &clock), (None, false));
        assert_eq!(*times.lock().unwrap(), [Time::from_us(10)]);
    }

    #[test]
    fn a_peripheral_waits_for_a_net_and_drives_through_its_async_context() {
        let mut nets = Nets::new();
        let (input, output) = (nets.add("IN"), nets.add("OUT"));
        let stimulus = nets.add_driver(input, BENCH, Electrical::PLACEHOLDER);
        let out = nets.add_driver(output, BENCH, Electrical::PLACEHOLDER);
        let (mut peripheral, _) = seeing(move |cx, _| async move {
            AsyncCx::changed(&cx, input).await;
            if AsyncCx::level(&cx, input) == Level::High {
                AsyncCx::drive(&cx, out, Drive::High);
            }
        });
        let (clock, mut waits) = (Clock::new(1_000_000), Waits::default());
        let mut poll = |cycle: u64, nets: &Nets| {
            let mut effects = Vec::new();
            waits.poll(&mut peripheral, &mut BusCx::new(cycle, nets, &clock, &mut effects));
            effects
        };
        assert_eq!(poll(0, &nets), []);
        nets.drive(stimulus, Drive::High, Time::from_us(7));
        let driven = Effect::Drive { driver: out, drive: Drive::High, time: Time::from_us(7) };
        assert_eq!(poll(7, &nets), [driven]);
    }

    /// A wait that is given up returns `None` at the first edge at or after
    /// the end of its span.
    #[test]
    fn a_peripheral_gives_up_a_wait_through_its_async_context() {
        let mut nets = Nets::new();
        let input = nets.add("IN");
        let (mut peripheral, times) = seeing(move |cx, times| async move {
            let given_up = AsyncCx::within(&cx, Time::from_ns(2_500), cx.changed(input)).await;
            assert_eq!(given_up, None);
            times.lock().unwrap().push(AsyncCx::now(&cx));
        });
        let (clock, mut waits) = (Clock::new(1_000_000), Waits::default());
        let mut poll = |cycle: u64| {
            waits.poll(&mut peripheral, &mut BusCx::new(cycle, &nets, &clock, &mut Vec::new()));
            (waits.next_cycle(), waits.nets())
        };
        assert_eq!(poll(0), (Some(3), vec![input]));
        assert_eq!(poll(3), (None, vec![]));
        assert_eq!(*times.lock().unwrap(), [Time::from_us(3)]);
    }

    #[test]
    fn a_peripheral_reports_a_finding_through_its_async_context() {
        let mut nets = Nets::new();
        let net = nets.add("IN");
        let finding = Finding::protocol(net, Time::ZERO, "a test");
        let (mut peripheral, _) = seeing(move |cx, _| async move { AsyncCx::report(&cx, finding) });
        let (clock, mut effects) = (Clock::new(1_000_000), Vec::new());
        peripheral.poll(&mut BusCx::new(0, &nets, &clock, &mut effects));
        assert_eq!(effects, [Effect::Finding(Finding::protocol(net, Time::ZERO, "a test"))]);
    }

    #[test]
    fn a_peripheral_stops_the_machine_on_what_is_not_modelled() {
        let (mut peripheral, _) = seeing(|cx, _| async move { cx.unmodelled("a test") });
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
        peripheral.poll(&mut cx);
        assert_eq!(cx.take_fault(), Some(PeripheralFault::Unmodelled { what: "a test" }));
    }

    #[test]
    fn a_peripheral_stops_the_machine_on_what_is_undefined() {
        let (mut peripheral, _) = seeing(|cx, _| async move { cx.undefined("a test") });
        let (nets, clock, mut effects) = (Nets::new(), Clock::new(1_000_000), Vec::new());
        let mut cx = BusCx::new(0, &nets, &clock, &mut effects);
        peripheral.poll(&mut cx);
        assert_eq!(cx.take_fault(), Some(PeripheralFault::Undefined { what: "a test" }));
    }
}
