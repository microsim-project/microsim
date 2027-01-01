//! The clock that the DCMI or the PSSI gets, and the inputs that it reads with
//! it.

use microsim_core::Finding;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::Time;
use microsim_core::sim::net::NetId;

use crate::u5::Line;
use crate::{Shared, u5};

/// How long an input holds its level before and after an edge that reads it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Window {
    pub setup: Time,
    pub hold: Time,
}

/// The lines of an interface.
pub(super) struct Lines<R: 'static> {
    cx: Cx<R>,
    clock: NetId,
    by: &'static str,
    /// The line of the chip.
    pub line: Line,
    /// The level of the clock, as last known.
    level: Option<bool>,
    /// When it last fell and rose.
    edges: [Option<Time>; 2],
    /// What was read at the last edge.
    read: Vec<(NetId, Window)>,
}

impl<R: 'static> Lines<R> {
    pub fn new(cx: Cx<R>, clock: NetId, by: &'static str) -> Lines<R> {
        let level = cx.level(clock).bit();
        let line = cx.access(|_, bus| u5::line(bus));
        Lines { cx, clock, by, line, level, edges: [None; 2], read: Vec::new() }
    }

    pub fn time(&self) -> Time {
        self.cx.access(|_, bus| bus.moment())
    }

    /// Whether the clock has risen or fallen, if it has. It may be as fast as
    /// `fastest`, in hertz.
    ///
    /// DS14216 rev 5 tables 122 to 124: its frequency is at most 0.4 times that
    /// of HCLK, and its duty cycle 30 % to 70 %. The model takes the latter as
    /// the shortest pulse, 30 % of the shortest period, as a clock that the
    /// other side stops now and then has no duty cycle.
    pub fn edge(&mut self, fastest: u64) -> Option<bool> {
        let high = self.level_of(self.clock)?;
        if self.level.replace(high) == Some(high) {
            return None;
        }
        let now = self.time();
        for (net, window) in std::mem::take(&mut self.read) {
            self.window_check(net, window);
        }
        let other = self.edges[usize::from(!high)];
        let same = self.edges[usize::from(high)].replace(now);
        let hclk = self.cx.access(|_, bus| bus.shared::<Shared>().clocks.hclk());
        let shortest = (1_000_000_000_000 / fastest).max(2_500_000_000_000 / hclk);
        // To the picosecond of a clock that is just that fast.
        if same.is_some_and(|same| (now - same).as_ps() + 1 < shortest) {
            self.cx.report(Finding::clock_frequency(self.clock, now, self.by));
        } else if other.is_some_and(|other| 10 * ((now - other).as_ps() + 1) < 3 * shortest) {
            self.cx.report(Finding::pulse_duration(self.clock, now, self.by));
        }
        Some(high)
    }

    /// What `net` carries, where a level that is neither high nor low is a
    /// finding.
    fn level_of(&self, net: NetId) -> Option<bool> {
        let level = self.cx.level(net);
        if let Some(finding) = Finding::unclear_input(level, net, self.time(), self.by) {
            self.cx.report(finding);
        }
        level.bit()
    }

    /// Read `net` at the edge of the clock that is now, and check `window` at
    /// the next one.
    pub fn read(&mut self, net: NetId, window: Window) -> Option<bool> {
        self.read.push((net, window));
        self.level_of(net)
    }

    /// Read several, the lowest bit first.
    pub fn bus_read(&mut self, nets: &[NetId], window: Window) -> u32 {
        nets.iter().enumerate().fold(0, |value, (bit, &net)| {
            value | u32::from(self.read(net, window) == Some(true)) << bit
        })
    }

    /// Report a change of `net` too close to the last edge.
    fn window_check(&self, net: NetId, window: Window) {
        // The edge now has not been noted yet.
        let Some(edge) = self.edges.iter().flatten().max().copied() else { return };
        let finding = self.cx.nets(|nets, _| {
            let change = nets.changes_in(net, ..edge + window.hold).next_back()?;
            if change.time > edge {
                Some(Finding::hold_time(net, change.time, self.by))
            } else if change.time + window.setup > edge {
                Some(Finding::setup_time(net, change.time, self.by))
            } else {
                None
            }
        });
        if let Some(finding) = finding {
            self.cx.report(finding);
        }
    }

    /// Report a pulse of `net` since the edge at `last` that no edge has read.
    pub fn pulse_check(&self, net: NetId, last: Option<Time>) {
        let Some(last) = last else { return };
        let now = self.time();
        let is_missed = self.cx.nets(|nets, _| {
            let mut level = nets.level_at(net, last).bit();
            let changes = nets.changes_in(net, last..=now).filter_map(|change| change.to.bit());
            changes.filter(|&to| level.replace(to) != Some(to)).count() > 1
        });
        if is_missed {
            self.cx.report(Finding::pulse_duration(net, now, self.by));
        }
    }
}
