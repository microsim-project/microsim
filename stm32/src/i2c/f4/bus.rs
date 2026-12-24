//! The I2C's side of the bus: its two lines, and what waits on them.

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::{Finding, PeripheralFault};

use super::{BUSY, Line, Regs, START, STOP, SWRST, State};

/// Why a transfer stopped short.
pub(super) enum Stopped {
    /// SWRST was set, or PE was cleared.
    Disabled,
    /// Another controller won the bus.
    Lost,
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
}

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
        };
        bus.resume();
        bus
    }

    /// Begin a transfer, as `by`.
    pub(super) fn begin(&mut self, by: &'static str) {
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
    pub(super) async fn event(&mut self) -> Event {
        let event = self.look();
        if event != Event::Other {
            return event;
        }
        self.wait(None).await;
        self.look()
    }

    /// Whether the I2C is still enabled, as when the transfer began.
    pub(super) fn check(&self) -> Result<(), Stopped> {
        if self.cx.regs(|regs| regs.enabled == self.enabled) {
            Ok(())
        } else {
            Err(Stopped::Disabled)
        }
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
    pub(super) async fn stretch(&self, done: impl Fn(&State) -> bool) -> Result<(), Stopped> {
        loop {
            self.check()?;
            if self.cx.regs(|regs| done(&regs.state)) {
                return Ok(());
            }
            self.cx.written().await;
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

    /// Change the registers at the cycle being processed, keeping the interrupt
    /// request from before for it, and drive the DMA requests that the change
    /// sets or clears.
    pub(super) fn change<T>(&self, change: impl FnOnce(&mut State) -> T) -> T {
        self.cx.access(|regs, bus| {
            let result = regs.noting(bus.cycle, |regs| change(&mut regs.state));
            regs.drive_outputs(bus);
            result
        })
    }
}
