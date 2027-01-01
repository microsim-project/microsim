//! The I2C's side of the bus: its two lines, and what waits on them.

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::{Finding, PeripheralFault};

use super::{BUSY, Line, PE, Regs, SMBUS, START, STOP, SWRST, State, TIMEOUT};
use crate::Shared;

/// Why a transfer stopped short.
pub(super) enum Stopped {
    /// SWRST was set, or PE was cleared.
    Disabled,
    /// Another controller won the bus.
    Lost,
    /// SCL was low for too long, in SMBus mode.
    TimedOut,
    /// Something the model does not cover, now a fault, or a finding.
    Faulted,
}

/// What happened on the bus.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Event {
    Start,
    Stop,
    /// SCL rose.
    Rise,
    /// SCL fell.
    Fall,
    /// Nothing of these: a register may have been written.
    Other,
}

/// What holds SCL low, for the limits on it in SMBus mode.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum Holder {
    /// Anyone.
    Any,
    /// The I2C, for software, as a controller in a byte or as a target in a
    /// message.
    Controller,
    Target,
    /// Another device, while the I2C is the controller.
    Other,
}

/// The lines, with the registers of the I2C on them.
pub(super) struct Bus<'a> {
    pub(super) cx: &'a Cx<Regs>,
    /// [`Regs::enabled`] when the transfer began.
    enabled: u64,
    pub(super) scl: Line,
    pub(super) sda: Line,
    /// What the I2C is on the bus, for findings.
    by: &'static str,
    /// SCL and SDA when they were last looked at, `false` for low.
    seen: (bool, bool),
    /// How often SCL rose since the last START, if the I2C has seen it.
    rises: Option<u32>,
    /// When SCL fell, while it is low and has not timed out.
    pub(super) low_since: Option<u64>,
    /// Since when both lines are high, if they are, and that time of the last
    /// idle time-out.
    high_since: Option<u64>,
    idled: Option<u64>,
    /// As what the I2C holds SCL low for software, and for how many cycles it
    /// has.
    holder: Holder,
    pub(super) held: u64,
}

/// TTIMEOUT,MIN and TLOW:SEXT of the SMBus specification 2.0 table 1, in
/// milliseconds: the PY32F040 Reference Manual V0.2 section 28.5.6 has both at
/// 25 ms, and TLOW:MEXT at 10 ms.
const LOW: u64 = 25;
const MASTER_EXTENDS: u64 = 10;

impl<'a> Bus<'a> {
    pub(super) fn new(cx: &'a Cx<Regs>) -> Self {
        let (scl, sda) = cx.regs(|regs| (regs.scl, regs.sda));
        let mut bus = Bus {
            cx,
            enabled: 0,
            scl,
            sda,
            by: "an I2C interface",
            seen: (true, true),
            rises: None,
            low_since: None,
            high_since: None,
            idled: None,
            holder: Holder::Target,
            held: 0,
        };
        bus.resume();
        bus
    }

    /// Begin a transfer, as `by`, which holds SCL low as `holder`.
    pub(super) fn begin(&mut self, by: &'static str, holder: Holder) {
        (self.holder, self.held) = (holder, 0);
        self.enabled = self.cx.regs(|regs| regs.enabled);
        self.by = by;
    }

    /// Whether SCL and SDA are not low. A line that floats, as one that no pin
    /// is routed to, is not.
    fn lines(&self) -> (bool, bool) {
        let high = |line: Line| self.cx.level(line.input) != Level::Low;
        (high(self.scl), high(self.sda))
    }

    /// Take the lines as they are, whatever happened on them.
    pub(super) fn resume(&mut self) {
        self.seen = self.lines();
        self.rises = None;
        let now = self.cx.now();
        self.low_since = (!self.seen.0).then(|| self.low_since.unwrap_or(now));
        self.high_since = (self.seen == (true, true)).then_some(now);
    }

    /// For how many cycles `holder` may hold SCL low in SMBus mode, if there is
    /// a limit.
    pub(super) fn limit(&self, holder: Holder) -> Option<u64> {
        self.cx.access(|regs, bus| {
            if regs.traits.smbus_extended {
                return match holder {
                    Holder::Any => regs.low_limit(),
                    Holder::Controller | Holder::Target => regs.extension_limit(),
                    Holder::Other => None,
                };
            }
            let milliseconds = if holder == Holder::Controller { MASTER_EXTENDS } else { LOW };
            let is_on = regs.state.cr1 & (PE | SMBUS) == PE | SMBUS;
            is_on.then(|| bus.shared::<Shared>().clocks.hclk() / 1000 * milliseconds)
        })
    }

    /// When SCL has been low for too long, if it is low.
    pub(super) fn low_limit(&self) -> Option<u64> {
        let since = self.low_since?.max(self.cx.regs(|regs| regs.timed_from));
        Some(since + self.limit(Holder::Any)?)
    }

    /// Since when the lines have been idle for the limit on that.
    fn idle_since(&self) -> Option<u64> {
        Some(self.high_since?.max(self.cx.regs(|regs| regs.timed_from)))
    }

    /// When both lines have been high for too long, if they are high and have
    /// not timed out.
    pub(super) fn idle_limit(&self) -> Option<u64> {
        let since = self.idle_since().filter(|_| self.idled != self.idle_since())?;
        Some(since + self.cx.regs(|regs| regs.idle_limit())?)
    }

    /// Set TIMEOUT if SCL has been low for too long outside a transfer, or both
    /// lines high.
    pub(super) fn time_out_if_idle(&mut self) {
        let limit = [self.low_limit(), self.idle_limit()].into_iter().flatten().min();
        if limit.is_some_and(|limit| self.cx.now() >= limit) {
            self.time_out();
        }
    }

    /// Report that another controller has the bus, if the series has that as a
    /// limit: [`Traits::lost_bus`](super::Traits::lost_bus).
    pub(super) fn lost_report(&self) {
        self.cx.access(|regs, bus| {
            if let Some(by) = regs.traits.lost_bus {
                bus.report(Finding::erratum(bus.time(), by));
            }
        });
    }

    /// Set TIMEOUT, once for this low or high period.
    pub(super) fn time_out(&mut self) {
        self.low_since = None;
        self.idled = self.idle_since();
        self.change(|state| state.sr1 |= TIMEOUT);
    }

    /// What happened since the lines were last looked at. Only levels count, as
    /// the I2C samples the lines with its clock: while that stops, as in Stop
    /// mode or by RCC, it sees nothing.
    ///
    /// Section 25.5.6, BUSY: "Set by hardware when SDA or SCL is detected low",
    /// "Hardware clears when a stop condition is detected", and "this
    /// information is still updated when the interface is disabled (PE = 0)".
    /// Section 25.5.1, STOP: "when a stop condition is detected, it is cleared
    /// by hardware".
    pub(super) fn look(&mut self) -> Event {
        let now = self.lines();
        let event = match (std::mem::replace(&mut self.seen, now), now) {
            ((false, _), (true, _)) => Event::Rise,
            ((true, _), (false, _)) => Event::Fall,
            ((true, true), (true, false)) => Event::Start,
            ((true, false), (true, true)) => Event::Stop,
            _ => Event::Other,
        };
        match event {
            Event::Fall => self.low_since = Some(self.cx.now()),
            Event::Rise => self.low_since = None,
            Event::Start | Event::Stop | Event::Other => {}
        }
        self.high_since = (now == (true, true)).then(|| self.high_since.unwrap_or(self.cx.now()));
        // SCL rises nine times for each byte, and once more for the STOP.
        let misplaced = event == Event::Stop
            && self.rises.take().is_some_and(|rises| rises % 9 != 1 || rises == 1);
        match (event, &mut self.rises) {
            (Event::Start, rises) => *rises = Some(0),
            (Event::Rise, Some(rises)) => *rises += 1,
            _ => {}
        }
        if misplaced {
            self.cx.access(|regs, bus| {
                if let Some(erratum) = regs.traits.misplaced_stop
                    && regs.state.cr1 & START != 0
                {
                    bus.report(Finding::erratum(bus.time(), erratum));
                }
            });
        }
        let cycle = self.cx.now();
        self.cx.regs(|regs| {
            if regs.state.cr1 & SWRST != 0 {
                return;
            }
            if now != (true, true) {
                regs.state.sr2 |= BUSY;
            }
            if event == Event::Stop {
                regs.state.sr2 &= !BUSY;
                regs.state.cr1 &= !STOP;
                regs.free_at = cycle;
            }
        });
        event
    }

    /// Wait for the lines or a register to change, or until `cycle`.
    pub(super) async fn wait(&self, cycle: Option<u64>) {
        let changes = [self.scl, self.sda].map(|line| self.cx.changed(line.input));
        let cycle = cycle.map(|cycle| self.cx.until(cycle));
        first(changes.into_iter().chain([self.cx.written()]).chain(cycle)).await;
    }

    /// What happens next, or happened since the lines were last looked at.
    pub(super) async fn event(&mut self) -> Result<Event, Stopped> {
        let event = self.look();
        if event != Event::Other {
            return Ok(event);
        }
        let limit = [self.low_limit(), self.idle_limit()].into_iter().flatten().min();
        self.wait(limit).await;
        let event = self.look();
        if event == Event::Other && limit.is_some_and(|limit| self.cx.now() >= limit) {
            return Err(Stopped::TimedOut);
        }
        Ok(event)
    }

    /// Whether the I2C is still enabled, as when the transfer began.
    pub(super) fn check(&self) -> Result<(), Stopped> {
        if self.cx.regs(|regs| regs.enabled == self.enabled) {
            Ok(())
        } else {
            Err(Stopped::Disabled)
        }
    }

    /// Report what works by luck in the transfer that begins.
    pub(super) fn risks_report(&self, is_controller: bool) {
        self.cx.access(|regs, bus| {
            for risk in regs.risks(is_controller, bus).into_iter().flatten() {
                bus.report(risk);
            }
        });
    }

    pub(super) fn fault(&self, what: &'static str) -> Stopped {
        self.cx.fault(PeripheralFault::Unmodelled { what });
        Stopped::Faulted
    }

    /// Wait until `cycle`.
    pub(super) async fn until(&self, cycle: u64) -> Result<(), Stopped> {
        loop {
            self.check()?;
            if self.cx.now() >= cycle {
                return Ok(());
            }
            first([self.cx.until(cycle), self.cx.written()]).await;
        }
    }

    /// Wait until the registers say `done`, holding SCL low meanwhile.
    pub(super) async fn stretch(&mut self, done: impl Fn(&State) -> bool) -> Result<(), Stopped> {
        let start = self.cx.now();
        loop {
            self.check()?;
            let held = self.held + self.cx.now() - start;
            if self.cx.regs(|regs| done(&regs.state)) {
                self.held = held;
                return Ok(());
            }
            let allowed = self.limit(self.holder).map(|limit| start + limit - self.held);
            let limit = allowed.into_iter().chain(self.low_limit()).min();
            if limit.is_some_and(|limit| self.cx.now() >= limit) {
                return Err(Stopped::TimedOut);
            }
            let limit = limit.map(|limit| self.cx.until(limit));
            first([self.cx.written()].into_iter().chain(limit)).await;
        }
    }

    /// Drive a line low, or release it high.
    pub(super) fn drive(&self, line: Line, high: bool) {
        self.cx.drive(line.driver, if high { Drive::High } else { Drive::Low });
    }

    /// The level of a line now, as a bit. A floating line, as without a
    /// pull-up, or one at a level nobody knows is a finding, and stops the
    /// transfer.
    pub(super) fn level(&self, line: Line) -> Result<bool, Stopped> {
        let (level, time) =
            self.cx.nets(|nets, clock| (nets.level(line.input), clock.time_of_edge(self.cx.now())));
        match Finding::unclear_input(level, line.input, time, self.by) {
            Some(finding) => {
                self.cx.report(finding);
                Err(Stopped::Faulted)
            }
            None => Ok(level == Level::High),
        }
    }

    /// Change the registers as [`change`] does.
    pub(super) fn change<T>(&self, how: impl FnOnce(&mut State) -> T) -> T {
        change(self.cx, how)
    }
}

/// Change the registers at the cycle being processed, keeping the interrupt
/// request from before for it, and drive the DMA requests that the change
/// sets or clears.
pub(super) fn change<T>(cx: &Cx<Regs>, change: impl FnOnce(&mut State) -> T) -> T {
    cx.access(|regs, bus| {
        let result = regs.noting(bus.cycle, |regs| change(&mut regs.state));
        regs.outputs_drive(bus);
        result
    })
}
