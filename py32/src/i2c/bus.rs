//! The I2C's side of the bus: its two lines, and what waits on them.

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::first;
use microsim_core::sim::net::{Drive, Level};
use microsim_core::{Finding, PeripheralFault};

use super::{Line, Regs, State};

/// Why a transfer stopped short.
pub(super) enum Stopped {
    /// SWRST was set, or PE was cleared.
    Disabled,
    /// Something the model does not cover, now a fault, or a finding.
    Faulted,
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
}

impl<'a> Bus<'a> {
    pub(super) fn new(cx: &'a Cx<Regs>, by: &'static str) -> Self {
        cx.regs(|regs| Bus { cx, enabled: regs.enabled, scl: regs.scl, sda: regs.sda, by })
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
            regs.drive_requests(bus);
            result
        })
    }
}
