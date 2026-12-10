//! A minimal executor for peripheral behaviour written as `async` code.
//!
//! Tasks are driven by simulation time and by signals from the peripheral's
//! register side, never by the wall clock. A task is only ever polled when
//! the thing it is waiting for has happened.
//!
//! The pattern is the one of a condition variable: state lives in the
//! shared registers, a signal only says "something changed", and the task
//! looks at the state again after waking.
//!
//! A task can read the nets and change its own registers. What it wants
//! changed outside the peripheral, it asks for as an [`Effect`].

use std::cell::{Cell, RefCell};
use std::future::Future;
use std::pin::Pin;
use std::rc::Rc;
use std::task::{Context, Poll, Waker};

use super::net::{Drive, DriverId, Nets};
use super::{Clock, Effect};

/// What a peripheral gets to work with when it runs: a read-only view of
/// the world, and a list for the changes it wants made to it.
pub struct Cx<'a> {
    /// The cycle of the peripheral's clock being processed.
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

/// Something that can wake a waiting task besides time.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Signal {
    /// The bus wrote one of the peripheral's registers.
    Write,
    /// A net the peripheral watches changed.
    Net,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Waiting {
    Cycle(u64),
    Signal(Signal),
    /// The task has finished.
    Never,
}

struct Shared<R> {
    regs: R,
    cycle: u64,
    /// Tasks cannot hold references across an `await`, so they reach the
    /// nets through a shared handle. Nothing writes the nets while tasks
    /// run.
    nets: Rc<RefCell<Nets>>,
    /// A copy of the peripheral's clock, renewed when the clock changes.
    clock: Option<Clock>,
    /// What the tasks asked for during the current run.
    effects: Vec<Effect>,
}

/// A task's view of its peripheral.
pub struct Handle<R> {
    shared: Rc<RefCell<Shared<R>>>,
    waiting: Rc<Cell<Waiting>>,
}

impl<R> Handle<R> {
    /// Use the registers. The borrow ends with the closure, so it cannot be
    /// held across an `await`.
    pub fn with<T>(&self, f: impl FnOnce(&mut R) -> T) -> T {
        f(&mut self.shared.borrow_mut().regs)
    }

    /// The clock cycle the task is running at.
    pub fn now(&self) -> u64 {
        self.shared.borrow().cycle
    }

    /// Use the registers together with the nets and the clock.
    pub fn board<T>(&self, f: impl FnOnce(&mut R, &Nets, &Clock) -> T) -> T {
        let shared = &mut *self.shared.borrow_mut();
        let clock = shared.clock.as_ref().expect("the clock is only available once tasks have run");
        f(&mut shared.regs, &shared.nets.borrow(), clock)
    }

    /// Change a driver now.
    pub fn drive(&self, driver: DriverId, drive: Drive) {
        let shared = &mut *self.shared.borrow_mut();
        let clock = shared.clock.as_ref().expect("the clock is only available once tasks have run");
        shared.effects.push(Effect::Drive { driver, drive, time: clock.time_of_edge(shared.cycle) });
    }

    /// Wait until the given clock cycle. Returns at once if it has passed.
    pub fn until(&self, cycle: u64) -> Wait<'_, R> {
        Wait { handle: self, waiting: Waiting::Cycle(cycle), armed: false }
    }

    /// Wait for the next signal of the given kind.
    pub fn signal(&self, signal: Signal) -> Wait<'_, R> {
        Wait { handle: self, waiting: Waiting::Signal(signal), armed: false }
    }
}

pub struct Wait<'a, R> {
    handle: &'a Handle<R>,
    waiting: Waiting,
    armed: bool,
}

impl<R> Future for Wait<'_, R> {
    type Output = ();

    fn poll(mut self: Pin<&mut Self>, _: &mut Context<'_>) -> Poll<()> {
        let done = match self.waiting {
            Waiting::Cycle(cycle) => self.handle.now() >= cycle,
            // The executor only polls again once the signal has arrived.
            _ => self.armed,
        };
        if done {
            return Poll::Ready(());
        }
        self.armed = true;
        self.handle.waiting.set(self.waiting);
        Poll::Pending
    }
}

struct Task {
    future: Pin<Box<dyn Future<Output = ()>>>,
    waiting: Rc<Cell<Waiting>>,
}

impl Task {
    fn poll(&mut self) {
        let mut context = Context::from_waker(Waker::noop());
        if self.future.as_mut().poll(&mut context).is_ready() {
            self.waiting.set(Waiting::Never);
        }
    }
}

/// The tasks of one peripheral, and the registers they share with its
/// synchronous side.
pub struct Tasks<R> {
    shared: Rc<RefCell<Shared<R>>>,
    tasks: Vec<Task>,
}

impl<R> Tasks<R> {
    /// `nets` must be the nets that every later [`Cx`] refers to.
    pub fn new(regs: R, nets: Rc<RefCell<Nets>>) -> Self {
        let shared = Shared { regs, cycle: 0, nets, clock: None, effects: Vec::new() };
        Tasks { shared: Rc::new(RefCell::new(shared)), tasks: Vec::new() }
    }

    /// Start a task. It runs up to its first `await` straight away, so it
    /// must not use the nets or the clock before that.
    pub fn spawn<F: Future<Output = ()> + 'static>(&mut self, make: impl FnOnce(Handle<R>) -> F) {
        let waiting = Rc::new(Cell::new(Waiting::Never));
        let handle = Handle { shared: self.shared.clone(), waiting: waiting.clone() };
        let mut task = Task { future: Box::pin(make(handle)), waiting };
        task.poll();
        self.tasks.push(task);
    }

    /// Use the registers from the synchronous side.
    pub fn regs<T>(&self, f: impl FnOnce(&mut R) -> T) -> T {
        f(&mut self.shared.borrow_mut().regs)
    }

    /// Run every task whose wait is over: those waiting for a cycle that
    /// has come, and those waiting for `signal`.
    pub fn run(&mut self, cx: &mut Cx, signal: Option<Signal>) {
        {
            let mut shared = self.shared.borrow_mut();
            shared.cycle = cx.cycle;
            if shared.clock.as_ref().is_none_or(|clock| clock.changes() != cx.clock.changes()) {
                shared.clock = Some(cx.clock.clone());
            }
        }
        for task in &mut self.tasks {
            let ready = match task.waiting.get() {
                Waiting::Cycle(cycle) => cycle <= cx.cycle,
                Waiting::Signal(wanted) => signal == Some(wanted),
                Waiting::Never => false,
            };
            if ready {
                task.poll();
            }
        }
        cx.effects.append(&mut self.shared.borrow_mut().effects);
    }

    /// The earliest cycle any task is waiting for.
    pub fn next_wake(&self) -> Option<u64> {
        self.tasks
            .iter()
            .filter_map(|task| match task.waiting.get() {
                Waiting::Cycle(cycle) => Some(cycle),
                _ => None,
            })
            .min()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::Time;
    use crate::sim::net::Level;

    #[test]
    fn tasks_wait_for_cycles_and_signals_and_can_drive_nets() {
        let nets = Rc::new(RefCell::new(Nets::new()));
        let net = nets.borrow_mut().add("OUT");
        let driver = nets.borrow_mut().add_driver(net);
        let clock = Clock::new(1_000_000); // 1 us per cycle

        let mut tasks: Tasks<Vec<u64>> = Tasks::new(Vec::new(), nets.clone());
        tasks.spawn(|p| async move {
            loop {
                p.signal(Signal::Write).await;
                p.drive(driver, Drive::High);
                let start = p.now();
                p.until(start + 10).await;
                p.drive(driver, Drive::Low);
                // Not `p.with(|log| log.push(p.now()))`: the handle is
                // already borrowed inside `with`, and that panics.
                let now = p.now();
                p.with(|log| log.push(now));
            }
        });
        assert_eq!(tasks.next_wake(), None);

        // Run the tasks, then apply what they asked for, as the simulation
        // root does.
        let run = |tasks: &mut Tasks<Vec<u64>>, cycle, signal| {
            let mut effects = Vec::new();
            tasks.run(&mut Cx { cycle, nets: &nets.borrow(), clock: &clock, effects: &mut effects }, signal);
            for effect in effects {
                let Effect::Drive { driver, drive, time } = effect else { panic!("unexpected {effect:?}") };
                nets.borrow_mut().drive(driver, drive, time);
            }
        };
        // Time passing and other signals do not wake it.
        run(&mut tasks, 5, None);
        run(&mut tasks, 6, Some(Signal::Net));
        assert_eq!(tasks.next_wake(), None);
        // A write does; then it waits for cycle 17.
        run(&mut tasks, 7, Some(Signal::Write));
        assert_eq!(tasks.next_wake(), Some(17));
        // A second write while it is busy is not waited for, so it is lost.
        run(&mut tasks, 9, Some(Signal::Write));
        run(&mut tasks, 16, None);
        assert_eq!(tasks.regs(|log| log.clone()), []);
        run(&mut tasks, 17, None);
        assert_eq!(tasks.regs(|log| log.clone()), [17]);
        assert_eq!(tasks.next_wake(), None);

        assert_eq!(
            nets.borrow().history(net),
            [(Time::ZERO, Level::Floating), (Time::from_us(7), Level::High), (Time::from_us(17), Level::Low)]
        );
    }
}
