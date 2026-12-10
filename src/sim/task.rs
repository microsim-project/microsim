//! A minimal executor for peripheral behaviour written as `async` code.
//!
//! Tasks are driven by simulation time and by signals from the peripheral's
//! register side, never by the wall clock. A task is only ever polled when
//! the thing it is waiting for has happened.
//!
//! The pattern is the one of a condition variable: state lives in the
//! shared registers, a signal only says "something changed", and the task
//! looks at the state again after waking.

use std::cell::{Cell, RefCell};
use std::future::Future;
use std::pin::Pin;
use std::rc::Rc;
use std::task::{Context, Poll, Waker};

use super::net::{Drive, DriverId, Nets};
use super::Clock;

/// What a peripheral gets to work with when it runs.
pub struct Cx<'a> {
    /// The clock cycle being processed.
    pub cycle: u64,
    pub nets: &'a mut Nets,
    pub clock: &'a Clock,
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
    /// The board, moved in for the duration of a run so that tasks can use
    /// it without holding references across an `await`.
    board: Option<(Nets, Clock)>,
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
    pub fn board<T>(&self, f: impl FnOnce(&mut R, &mut Nets, &Clock) -> T) -> T {
        let shared = &mut *self.shared.borrow_mut();
        let (nets, clock) = shared.board.as_mut().expect("the board is only available while tasks run");
        f(&mut shared.regs, nets, clock)
    }

    /// Change a driver now.
    pub fn drive(&self, driver: DriverId, drive: Drive) {
        let now = self.now();
        self.board(|_, nets, clock| nets.drive(driver, drive, clock.time_of_edge(now)));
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
    pub fn new(regs: R) -> Self {
        Tasks { shared: Rc::new(RefCell::new(Shared { regs, cycle: 0, board: None })), tasks: Vec::new() }
    }

    /// Start a task. It runs up to its first `await` straight away, so it
    /// must not touch the board before that.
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
            shared.board = Some((std::mem::take(cx.nets), *cx.clock));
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
        let (nets, _) = self.shared.borrow_mut().board.take().expect("board was lent above");
        *cx.nets = nets;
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
        let mut nets = Nets::new();
        let net = nets.add("OUT");
        let driver = nets.add_driver(net);
        let clock = Clock::new(1_000_000); // 1 us per cycle

        let mut tasks: Tasks<Vec<u64>> = Tasks::new(Vec::new());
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

        let mut run = |tasks: &mut Tasks<Vec<u64>>, cycle, signal| {
            tasks.run(&mut Cx { cycle, nets: &mut nets, clock: &clock }, signal);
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
            nets.history(net),
            [(Time::ZERO, Level::Floating), (Time::from_us(7), Level::High), (Time::from_us(17), Level::Low)]
        );
    }
}
