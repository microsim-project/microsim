//! Peripherals written as `async` code.
//!
//! An async peripheral is two things: its registers, a plain struct that
//! implements [`Registers`] for what a bus access does; and one `async`
//! function for everything that happens over time. The function gets a
//! [`Cx`], through which it reaches the registers, waits for cycles of the
//! chip's clock, for nets and for register writes, and drives pins.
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
//! always counts. Parts that go on side by side, such as a transmitter and
//! a receiver, are joined with [`crate::sim::join`].
//!
//! Like anything else in the simulation, the function sees the nets as they
//! are at the start of the instant, and what it drives is applied when
//! everything at that instant has run.

use std::cell::{Cell, RefCell};
use std::future::Future;
use std::pin::Pin;
use std::rc::Rc;
use std::task::{Context, Poll, Waker};

use super::{BusCx, MemoryMapped, Peripheral, Size};
use crate::fault::Fault;
use crate::finding::Finding;
use crate::sim::net::{Drive, DriverId, Level, NetId, Nets};
use crate::sim::{Clock, Effect, Loan};

/// The register side of an async peripheral.
pub trait Registers: 'static {
    /// Read a register during `cx.cycle`. The value is zero-extended.
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault>;

    /// Write the low `size` bytes of `value` to a register. The new value
    /// takes effect at the clock edge `cx.cycle`.
    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault>;

    /// The interrupts requested at the clock edge `cycle`, one bit per
    /// vector number.
    fn interrupts(&self, _cycle: u64) -> u32 {
        0
    }

    /// The CPU has entered the handler for `vector`.
    fn acknowledge(&mut self, _vector: u32) {}
}

/// What the peripheral and its `async` function share.
struct Shared<R> {
    regs: RefCell<R>,
    /// How often a register has been written.
    writes: Cell<u64>,
    /// The cycle being processed, and the world, while the function runs.
    cycle: Cell<u64>,
    nets: Loan<Nets>,
    clock: Loan<Clock>,
    /// What the function asked for in the current run.
    effects: RefCell<Vec<Effect>>,
    wake: Cell<Option<u64>>,
    watch: RefCell<Vec<NetId>>,
}

const OUTSIDE: &str = "a peripheral's context only works while its function runs";

/// An async peripheral's handle to its registers, its chip and the nets.
pub struct Cx<R> {
    shared: Rc<Shared<R>>,
}

impl<R> Cx<R> {
    /// Use the registers. The borrow ends with the closure, so it cannot
    /// be held across an `await`. Do not call this again inside the
    /// closure.
    pub fn regs<T>(&self, access: impl FnOnce(&mut R) -> T) -> T {
        access(&mut self.shared.regs.borrow_mut())
    }

    /// The cycle of the chip's clock being processed.
    pub fn now(&self) -> u64 {
        self.nets(|_, _| self.shared.cycle.get())
    }

    /// Look at the nets, with the chip's clock to tell when its cycles
    /// were.
    pub fn nets<T>(&self, read: impl FnOnce(&Nets, &Clock) -> T) -> T {
        self.shared
            .nets
            .with(OUTSIDE, |nets| self.shared.clock.with(OUTSIDE, |clock| read(nets, clock)))
    }

    pub fn level(&self, net: NetId) -> Level {
        self.nets(|nets, _| nets.level(net))
    }

    /// Change a driver at the cycle being processed. Nothing sees the
    /// change before the next wait.
    pub fn drive(&self, driver: DriverId, drive: Drive) {
        let time = self.nets(|_, clock| clock.time_of_edge(self.shared.cycle.get()));
        self.shared.effects.borrow_mut().push(Effect::Drive { driver, drive, time });
    }

    /// Report something probably wrong. See [`crate::finding`].
    pub fn report(&self, finding: Finding) {
        self.shared.effects.borrow_mut().push(Effect::Finding(finding));
    }

    fn wait(&self, on: On) -> Wait<'_, R> {
        Wait { shared: &self.shared, on }
    }

    /// Wait until the given cycle. Returns at once if it has passed.
    pub fn until(&self, cycle: u64) -> Wait<'_, R> {
        self.wait(On::Cycle(cycle))
    }

    /// Wait for `count` cycles of the chip's clock, however long they are.
    pub fn clocks(&self, count: u64) -> Wait<'_, R> {
        self.until(self.now() + count)
    }

    /// Wait for the net's level to change, counting from this call.
    pub fn changed(&self, net: NetId) -> Wait<'_, R> {
        self.wait(On::Net(net, self.nets(|nets, _| nets.changes(net))))
    }

    /// Wait for a register of this peripheral to be written, counting from
    /// this call. Which one and what value is for the registers to
    /// remember.
    pub fn written(&self) -> Wait<'_, R> {
        self.wait(On::Written(self.shared.writes.get()))
    }
}

enum On {
    Cycle(u64),
    /// A net, and its change count when the wait began.
    Net(NetId, u64),
    /// The number of register writes when the wait began.
    Written(u64),
}

/// A wait for one thing. Created by the methods of [`Cx`].
pub struct Wait<'a, R> {
    shared: &'a Shared<R>,
    on: On,
}

impl<R> Future for Wait<'_, R> {
    type Output = ();

    fn poll(self: Pin<&mut Self>, _: &mut Context<'_>) -> Poll<()> {
        let shared = self.shared;
        let done = match self.on {
            On::Cycle(cycle) => shared.nets.with(OUTSIDE, |_| shared.cycle.get() >= cycle),
            On::Net(net, seen) => shared.nets.with(OUTSIDE, |nets| nets.changes(net) != seen),
            On::Written(seen) => shared.writes.get() != seen,
        };
        if done {
            return Poll::Ready(());
        }
        match self.on {
            On::Cycle(cycle) => {
                shared
                    .wake
                    .set(Some(shared.wake.get().map_or(cycle, |earlier| earlier.min(cycle))));
            }
            On::Net(net, _) => shared.watch.borrow_mut().push(net),
            // The chip polls after every write anyway.
            On::Written(_) => {}
        }
        Poll::Pending
    }
}

/// An async peripheral: registers of type `R`, and the function that runs
/// alongside them.
pub struct Async<R> {
    shared: Rc<Shared<R>>,
    /// `None` once the function has returned.
    behaviour: Option<Pin<Box<dyn Future<Output = ()>>>>,
}

impl<R: Registers> Async<R> {
    pub fn new<F: Future<Output = ()> + 'static>(
        regs: R,
        behaviour: impl FnOnce(Cx<R>) -> F,
    ) -> Self {
        let shared = Rc::new(Shared {
            regs: RefCell::new(regs),
            writes: Cell::new(0),
            cycle: Cell::new(0),
            nets: Loan::default(),
            clock: Loan::default(),
            effects: RefCell::default(),
            wake: Cell::new(None),
            watch: RefCell::default(),
        });
        let behaviour: Pin<Box<dyn Future<Output = ()>>> =
            Box::pin(behaviour(Cx { shared: shared.clone() }));
        Async { shared, behaviour: Some(behaviour) }
    }

    /// Look at the registers from outside, as the chip does for the things
    /// that are particular to one kind of peripheral.
    pub fn regs<T>(&self, read: impl FnOnce(&R) -> T) -> T {
        read(&self.shared.regs.borrow())
    }
}

impl<R: Registers> MemoryMapped for Async<R> {
    fn read(&mut self, addr: u32, size: Size, cx: &mut BusCx) -> Result<u32, Fault> {
        self.shared.regs.borrow_mut().read(addr, size, cx)
    }

    fn write(&mut self, addr: u32, size: Size, value: u32, cx: &mut BusCx) -> Result<(), Fault> {
        // A refused write is no write: `written()` waiters stay asleep.
        self.shared.regs.borrow_mut().write(addr, size, value, cx)?;
        self.shared.writes.set(self.shared.writes.get() + 1);
        Ok(())
    }
}

impl<R: Registers> Peripheral for Async<R> {
    fn poll(&mut self, cx: &mut BusCx) {
        let Some(behaviour) = self.behaviour.as_mut() else { return };
        let shared = &self.shared;
        shared.cycle.set(cx.cycle);
        shared.wake.set(None);
        shared.watch.borrow_mut().clear();

        let mut context = Context::from_waker(Waker::noop());
        let poll = || behaviour.as_mut().poll(&mut context);
        let finished = shared.nets.lend(cx.nets, || shared.clock.lend(cx.clock, poll)).is_ready();
        if finished {
            self.behaviour = None;
        }

        cx.effects.append(&mut shared.effects.borrow_mut());
        if let Some(cycle) = shared.wake.take() {
            cx.wake_at(cycle);
        }
        for net in shared.watch.borrow_mut().drain(..) {
            cx.watch(net);
        }
    }

    fn interrupts(&self, cycle: u64) -> u32 {
        self.shared.regs.borrow().interrupts(cycle)
    }

    fn acknowledge(&mut self, vector: u32) {
        self.shared.regs.borrow_mut().acknowledge(vector);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::Time;

    /// A one-shot pulse generator: writing a length to its register drives
    /// its pin high for that many cycles. While a pulse is running, further
    /// writes are remembered and start the next pulse straight after.
    struct Pulse {
        out: DriverId,
        queued: Vec<u8>,
    }

    impl Registers for Pulse {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
            Ok(self.queued.len() as u32)
        }

        fn write(&mut self, _: u32, _: Size, value: u32, _: &mut BusCx) -> Result<(), Fault> {
            self.queued.push(value as u8);
            Ok(())
        }
    }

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
        /// The cycle the peripheral last asked to be polled at.
        wake: Option<u64>,
    }

    impl Bench {
        fn new() -> Self {
            let mut nets = Nets::new();
            let net = nets.add("OUT");
            let out = nets.add_driver(net);
            let pulse = Async::new(Pulse { out, queued: Vec::new() }, pulses);
            Bench { clock: Clock::new(1_000_000), nets, net, pulse, wake: None }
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
                self.pulse.poll(&mut cx);
                self.wake = cx.take_requests().0;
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
        let mut cx = None;
        let _pulse = Async::new(0u8, |handle: Cx<u8>| {
            cx = Some(Cx { shared: handle.shared.clone() });
            async {}
        });
        cx.unwrap().now();
    }

    /// Registers that refuse every write, and count how often their
    /// function saw one.
    #[derive(Default)]
    struct ReadOnly {
        seen: u32,
    }

    impl Registers for ReadOnly {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
            Ok(self.seen)
        }
        fn write(&mut self, _: u32, _: Size, _: u32, _: &mut BusCx) -> Result<(), Fault> {
            Err(Fault::Unmodelled { what: "a read-only register" })
        }
    }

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

    impl Registers for u8 {
        fn read(&mut self, _: u32, _: Size, _: &mut BusCx) -> Result<u32, Fault> {
            Ok(u32::from(*self))
        }
        fn write(&mut self, _: u32, _: Size, value: u32, _: &mut BusCx) -> Result<(), Fault> {
            *self = value as u8;
            Ok(())
        }
    }
}
