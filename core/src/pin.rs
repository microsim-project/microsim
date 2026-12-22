//! Pins of parts: digital logic is written as `async` processes on them.
//!
//! A part is a task that waits for edges on its input pins and drives its
//! output pins, much as a process in VHDL or an `always` block in Verilog
//! does. A D flip-flop with an asynchronous reset:
//!
//! ```
//! # use microsim_core::sim::net::Electrical;
//! # use microsim_core::sim::{Sim, Time, first};
//! # use microsim_core::pin::{In, Out};
//! # let mut sim = Sim::new();
//! # let [d, clk, rst_n, q] = ["D", "CLK", "RST_N", "Q"].map(|name| sim.add_net(name));
//! let u1 = sim.add_component("U1", None);
//! let mut u1 = sim.build(u1);
//! let (d, clk, rst_n) = (In::new(&u1, d), In::new(&u1, clk), In::new(&u1, rst_n));
//! let mut q = Out::delayed(&mut u1, q, Time::from_ns(15), Electrical::PLACEHOLDER);
//! u1.spawn(move |_| async move {
//!     loop {
//!         match first([clk.rising(), rst_n.falling()]).await {
//!             (0, ()) => q.set(d.is_high()),
//!             _ => q.set(false),
//!         }
//!     }
//! });
//! ```
//!
//! Pins are handles: `Copy`, `Send`, and only usable inside a running task
//! of the simulation they were made for, like everything else a task
//! holds.
//!
//! # Delays
//!
//! An output made with [`Out::delayed`] changes some time after it is told
//! to, as the output of a real gate does. The delay is inertial: a change
//! that is overtaken by another before it happens never happens, so a pulse
//! shorter than the delay does not get through.
//!
//! # Unknown levels
//!
//! A net can float, because nothing drives it, or be driven to a level
//! nobody knows, such as a register's before it is first loaded: see
//! [`sim::net`](crate::sim::net). Combinational logic made with the `gate`
//! of `microsim-parts` passes either on as a level nobody knows: while any
//! input is not a plain 0 or 1, its output is driven to an unknown level. This
//! is more pessimistic than a real gate, whose output an AND with one low input
//! would settle.
//!
//! A part that samples an input, such as a flip-flop on its clock edge,
//! reads either as low and reports a finding:
//! [`FloatingInput`](crate::FindingKind::FloatingInput) or
//! [`UnknownInput`](crate::FindingKind::UnknownInput). Unknowns are
//! found where a value is used, not every time one passes through a gate
//! while the board settles.
//!
//! # Input timing
//!
//! [`check`] has checks of input timing, such as a clock's maximum frequency.

use std::collections::VecDeque;
use std::future::Future;
use std::pin::Pin;
use std::task::{Context, Poll};

use crate::Finding;
use crate::sim::net::{Drive, DriverId, Electricals, Level, NetId, Thresholds};
use crate::sim::task::Wait;
use crate::sim::{Builder, Signal, State, TaskCx, Time, first};

pub mod check;

/// An input pin: a part's view of a net.
#[derive(Clone, Copy, Debug)]
pub struct In {
    cx: TaskCx,
    net: NetId,
    by: &'static str,
    thresholds: Option<Thresholds>,
}

impl In {
    pub fn new(sim: &Builder, net: NetId) -> In {
        In { cx: sim.cx(), net, by: "a logic input", thresholds: None }
    }

    /// Read the net by its voltage against the part's rails, with the
    /// input's VIL and VIH: see [`TaskCx::read`]. Without them the input
    /// reads the net's level, whatever the voltages of who drives it.
    pub fn thresholds(self, thresholds: Thresholds) -> In {
        In { thresholds: Some(thresholds), ..self }
    }

    /// Name the input in findings by its pin, such as "SER".
    ///
    /// The part is named by the component the input was made in, if any:
    /// see [`Sim::build`](crate::sim::Sim::build).
    pub fn named(self, by: &'static str) -> In {
        In { by, ..self }
    }

    pub fn net(self) -> NetId {
        self.net
    }

    /// What the input reads: the net's level, or with
    /// [thresholds](In::thresholds), what its voltage makes of it.
    pub fn level(self) -> Level {
        match self.thresholds {
            Some(thresholds) => self.cx.read(self.net, thresholds),
            None => self.cx.level(self.net),
        }
    }

    /// The level as a bit, if it is a plain 0 or 1.
    pub fn bit(self) -> Option<bool> {
        self.level().bit()
    }

    /// Sample the input as a bit. A floating level, or one nobody knows, is
    /// reported as a finding and gives `None`.
    pub fn sample(self) -> Option<bool> {
        let level = self.level();
        if let Some(finding) = Finding::unclear_input(level, self.net, self.cx.now(), self.by) {
            self.cx.report(finding);
        }
        level.bit()
    }

    /// Sample the input. A floating level, or one nobody knows, reads as
    /// low and is reported as a finding.
    pub fn is_high(self) -> bool {
        self.sample() == Some(true)
    }

    /// When the level last changed: the start of the level it has now.
    pub fn changed_at(self) -> Time {
        let now = self.cx.now();
        self.cx.nets(|nets| nets.stretch_at(self.net, now).0)
    }

    /// The level before the one it has now, and when that began, if it has
    /// changed at all.
    pub fn previous(self) -> Option<(Time, Level)> {
        let now = self.cx.now();
        self.cx.nets(|nets| {
            let last = nets.changes_in(self.net, ..=now).next_back()?;
            Some(nets.stretch_at(self.net, last.time - Time::from_ps(1)))
        })
    }

    /// Wait for the level to change, counting from this call.
    pub fn changed(self) -> Wait {
        self.cx.changed(self.net)
    }

    /// Wait for the level to change to high, from whatever it was.
    pub fn rising(self) -> Edge {
        Edge { input: self, to: Level::High, wait: self.changed() }
    }

    /// Wait for the level to change to low, from whatever it was.
    pub fn falling(self) -> Edge {
        Edge { input: self, to: Level::Low, wait: self.changed() }
    }
}

/// A wait for an input to change to a level. See [`In::rising`].
pub struct Edge {
    input: In,
    to: Level,
    wait: Wait,
}

impl Future for Edge {
    type Output = ();

    fn poll(mut self: Pin<&mut Self>, context: &mut Context<'_>) -> Poll<()> {
        loop {
            if Pin::new(&mut self.wait).poll(context).is_pending() {
                return Poll::Pending;
            }
            if self.input.level() == self.to {
                return Poll::Ready(());
            }
            self.wait = self.input.changed();
        }
    }
}

/// The propagation delays of an output: tPLH to high and tPHL to low.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Delays {
    /// tPLH, to high.
    pub rise: Time,
    /// tPHL, to low.
    pub fall: Time,
}

impl Delays {
    /// Delays of `rise` and `fall` nanoseconds.
    pub const fn ns(rise: u64, fall: u64) -> Delays {
        Delays { rise: Time::from_ns(rise), fall: Time::from_ns(fall) }
    }

    /// The delay to `drive`: to high or low its own, and to anything else,
    /// such as a level nobody knows, the shorter.
    pub fn to(self, drive: Drive) -> Time {
        match drive {
            Drive::High => self.rise,
            Drive::Low => self.fall,
            _ => self.rise.min(self.fall),
        }
    }
}

/// An output pin: a driver on a net, with or without a delay.
#[derive(Clone)]
pub struct Out {
    cx: TaskCx,
    driver: DriverId,
    delayed: Option<Delayed>,
}

#[derive(Clone)]
struct Delayed {
    /// To high, such as tPLH.
    rise: Time,
    /// To low, such as tPHL.
    fall: Time,
    schedule: State<Schedule>,
    wake: Signal,
}

/// What a delayed output drives, and what it will drive.
struct Schedule {
    driven: Drive,
    /// Changes still to make, oldest first.
    next: VecDeque<(Drive, Time)>,
}

impl Schedule {
    /// The output drives nothing, and nothing is to come.
    const RELEASED: Schedule = Schedule { driven: Drive::HighZ, next: VecDeque::new() };
}

impl Out {
    /// An output that changes as soon as it is told to, and drives its net
    /// with `electricals`.
    pub fn new(sim: &mut Builder, net: NetId, electricals: impl Into<Electricals>) -> Out {
        Out { cx: sim.cx(), driver: sim.add_driver(net, electricals), delayed: None }
    }

    /// An output that changes `delay` after it is told to, unless told
    /// otherwise with [`Out::drive_after`]. See the crate's documentation for
    /// how delays work.
    pub fn delayed(
        sim: &mut Builder,
        net: NetId,
        delay: Time,
        electricals: impl Into<Electricals>,
    ) -> Out {
        Out::delayed_by_edge(sim, net, delay, delay, electricals)
    }

    /// An output that rises `rise` and falls `fall` after it is told to, as
    /// tPLH and tPHL say. Any other change, such as to a level nobody
    /// knows, comes after the shorter of the two.
    pub fn delayed_by_edge(
        sim: &mut Builder,
        net: NetId,
        rise: Time,
        fall: Time,
        electricals: impl Into<Electricals>,
    ) -> Out {
        let mut out = Out::new(sim, net, electricals);
        let schedule = sim.state(Schedule::RELEASED);
        let wake = sim.signal();
        let (driver, applied) = (out.driver, schedule.clone());
        sim.spawn(move |cx| apply(cx, driver, applied, wake));
        out.delayed = Some(Delayed { rise, fall, schedule, wake });
        out
    }

    /// Make the output push-pull, named `by`: while it drives its net,
    /// another driver that drives the net too is a
    /// [`Contention`](crate::FindingKind::Contention) finding. See
    /// [`Builder::push_pull`].
    pub fn push_pull(self, sim: &mut Builder, by: &'static str) -> Out {
        sim.push_pull(self.driver, by);
        self
    }

    /// Drive the output, after its delay if it has one.
    pub fn drive(&mut self, drive: Drive) {
        match &self.delayed {
            Some(delayed) => {
                let delay = Delays { rise: delayed.rise, fall: delayed.fall }.to(drive);
                self.drive_after(drive, delay);
            }
            None => self.cx.drive(self.driver, drive),
        }
    }

    /// Drive the output after a delay of its own, for a part whose delay
    /// depends on the input that caused the change. Only for an output made
    /// with [`Out::delayed`].
    pub fn drive_after(&mut self, drive: Drive, delay: Time) {
        let delayed = self.delayed.as_mut().expect("an output made with Out::new has no delay");
        let now = self.cx.now();
        let at = now + delay;
        let changed = delayed.schedule.with(|schedule| {
            if schedule.next.back().is_some_and(|&(last, _)| last == drive) {
                // On its way already: telling it again must not delay it.
                return false;
            }
            // A change due now happens now, whichever task runs first.
            // Those still to come are overtaken.
            let before = schedule.next.len();
            schedule.next.retain(|&(_, at)| at <= now);
            let overtaken = schedule.next.len() != before;
            let will_drive = schedule.next.back().map_or(schedule.driven, |&(drive, _)| drive);
            let adds = will_drive != drive;
            if adds {
                schedule.next.push_back((drive, at));
            }
            overtaken || adds
        });
        if changed {
            delayed.wake.raise();
        }
    }

    pub fn set(&mut self, high: bool) {
        self.drive(if high { Drive::High } else { Drive::Low });
    }

    /// Stop driving.
    pub fn release(&mut self) {
        self.drive(Drive::HighZ);
    }
}

/// Make a delayed output's changes when they are due. If the power is lost,
/// those still to come never do, and the output is released.
async fn apply(cx: TaskCx, driver: DriverId, mut schedule: State<Schedule>, wake: Signal) {
    loop {
        cx.while_powered(apply_powered(cx, driver, schedule.clone(), wake)).await;
        // Nothing tells the output to change before the power is back.
        schedule.with(|schedule| *schedule = Schedule::RELEASED);
        cx.power_on().await;
    }
}

async fn apply_powered(cx: TaskCx, driver: DriverId, mut schedule: State<Schedule>, wake: Signal) {
    loop {
        match schedule.get(|schedule| schedule.next.front().copied()) {
            None => wake.wait().await,
            Some((drive, at)) if at <= cx.now() => {
                cx.drive(driver, drive);
                schedule.with(|schedule| {
                    schedule.next.pop_front();
                    schedule.driven = drive;
                });
            }
            Some((_, at)) => {
                // Woken by either, it looks at the schedule again.
                let _ = first([cx.until(at), wake.wait()]).await;
            }
        }
    }
}

#[cfg(test)]
mod tests;
