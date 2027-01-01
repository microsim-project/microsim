//! The edge detector of an input capture or a fault protection unit, whose
//! source the timer's own registers select, with its noise canceler.
//!
//! The ATtiny261A, 461A and 861A have two, of Timer/Counter0's input capture
//! (doc8197C section 11.5) and of Timer/Counter1's fault protection (section
//! 12.10). Both look at a pin or, with a bit of the timer's set, at the analog
//! comparator's ACO.
//!
//! The input capture of the ATtiny40's Timer/Counter1 is the same (doc8263B
//! section 12.5), but for ACIC, which is the comparator's there (section
//! 14.2.1). The detector then follows the net that the comparator drives with
//! it.
//!
//! Both sections have the source "sampled using the same technique" as T0, with
//! an edge detector that is "identical". The datasheet does not say how long
//! after an edge the unit acts. An ATmega2560, whose datasheet has the same
//! words of its input capture, acts at the edge whose sample sees the change
//! (see [`crate::timer16`]), and so does the model.
//!
//! The noise canceler lets a change pass once four samples in a row are equal,
//! and "introduces an additional delay of four system clock cycles" (sections
//! 11.5.2 and 12.10.2).
// TODO: measure on hardware when both units act, with the noise canceler and
// without.

use microsim_core::Finding;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{InputId, Level, NetId};

use crate::gpio::sample_time;
use crate::timer::{changed_since, edges_seen, net_changed_since, net_edges_seen};

/// The samples that the noise canceler needs to be equal, and the cycles of the
/// chip's clock by which it delays a change.
const CANCELER: u64 = 4;

/// What an edge detector can look at.
#[derive(Clone, Copy, Debug)]
pub struct Source {
    pub pin: InputId,
    /// The net that is high while ACO is.
    pub aco: NetId,
    /// The net that is high while the comparator's ACIC selects ACO, where no
    /// bit of the timer's does.
    pub acic: Option<NetId>,
}

/// Which source an edge detector looks at, and what for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Select {
    /// ACO rather than the pin, where a bit of the timer's selects it.
    pub comparator: bool,
    /// Rising edges rather than falling ones.
    pub rising: bool,
    /// The noise canceler is on.
    pub cancels_noise: bool,
}

#[derive(Clone, Debug)]
pub struct EdgeDetector {
    source: Source,
    select: Select,
    /// What it is, in findings.
    by: &'static str,
    /// The level of the source as last sampled, and the edge from which it has
    /// had it.
    sampled: bool,
    since: u64,
    /// The level after the noise canceler.
    high: bool,
    /// The edge up to which it has run.
    done: u64,
    /// The source has changed, so that the next edge samples it.
    is_moved: bool,
}

impl EdgeDetector {
    pub fn new(source: Source, by: &'static str) -> Self {
        EdgeDetector {
            source,
            select: Select::default(),
            by,
            sampled: false,
            since: 0,
            high: false,
            done: 0,
            is_moved: false,
        }
    }

    /// Look as `select` has it from the edge after the last one run.
    ///
    /// "Be aware that changing trigger source can trigger a capture" (section
    /// 11.5.1), and the fault protection (section 12.10.1): another level of
    /// the new source is an edge.
    pub fn select(&mut self, select: Select) {
        self.is_moved |= select.comparator != self.select.comparator;
        self.select = select;
    }

    /// Whether it looks at ACO at `time`, and not at the pin.
    fn is_on_aco(&self, time: Time, cx: &BusCx) -> bool {
        match self.source.acic {
            Some(acic) => cx.nets.level_at(acic, time) == Level::High,
            None => self.select.comparator,
        }
    }

    fn level_at(&self, time: Time, cx: &BusCx) -> Level {
        if self.is_on_aco(time, cx) {
            cx.nets.level_at(self.source.aco, time)
        } else {
            cx.nets.reading_at(self.source.pin, time)
        }
    }

    /// Run for every edge up to `to`, and return those at which it finds an
    /// edge of the kind selected. An unclear level of the pin is a finding if
    /// it `matters`.
    ///
    /// It runs only while the chip does, from the level that the source has as
    /// the chip comes out of reset.
    pub fn run(&mut self, to: u64, matters: bool, cx: &mut BusCx) -> Vec<u64> {
        let mut found = Vec::new();
        let Some(running) = cx.running_since().filter(|&running| running <= to) else {
            self.done = self.done.max(to);
            return found;
        };
        if running >= self.done {
            // The edge after the one the chip runs from sees what the reset
            // did to the pins.
            self.done = running + 1;
            let time = sample_time(cx.clock, self.done);
            self.high = self.level_at(time, cx) == Level::High;
            (self.sampled, self.since) = (self.high, self.done);
        }
        if to <= self.done {
            return found;
        }
        let moved = std::mem::take(&mut self.is_moved).then_some(self.done + 1);
        let mut edges = Vec::from_iter(moved);
        if self.may_be_on_pin() {
            edges.extend(edges_seen(cx, self.source.pin, self.done, to));
        }
        for net in self.nets() {
            edges.extend(net_edges_seen(cx, net, self.done, to));
        }
        edges.sort_unstable();
        edges.dedup();
        for edge in edges {
            self.settle(edge - 1, &mut found);
            let time = sample_time(cx.clock, edge);
            let level = self.level_at(time, cx);
            self.unclear_report(level, time, matters, cx);
            if (level == Level::High) != self.sampled {
                (self.sampled, self.since) = (level == Level::High, edge);
            }
        }
        self.settle(to, &mut found);
        self.done = to;
        found
    }

    /// Let the last level sampled through by the edge `to`, if it has lasted,
    /// and add the edge at which it is one that is looked for to `found`.
    fn settle(&mut self, to: u64, found: &mut Vec<u64>) {
        let Some(at) = self.passes_at().filter(|&at| at <= to) else { return };
        self.high = self.sampled;
        if self.high == self.select.rising {
            found.push(at);
        }
    }

    /// The edge at which the last level sampled passes, if it has not yet.
    fn passes_at(&self) -> Option<u64> {
        let delay = if self.select.cancels_noise { CANCELER } else { 0 };
        (self.high != self.sampled).then(|| (self.since + delay).max(self.done + 1))
    }

    fn unclear_report(&self, level: Level, time: Time, matters: bool, cx: &mut BusCx) {
        if !matters || self.is_on_aco(time, cx) {
            return;
        }
        let net = cx.nets.input_net(self.source.pin);
        if let Some(finding) = Finding::unclear_input(level, net, time, self.by)
            && (level != Level::Floating || cx.nets.is_shared(net))
        {
            cx.report(finding);
        }
    }

    /// Whether it looks at the pin, or may do as the comparator's ACIC changes.
    fn may_be_on_pin(&self) -> bool {
        self.source.acic.is_some() || !self.select.comparator
    }

    /// The nets besides the pin's that it looks at: ACO, and ACIC where there
    /// is one.
    fn nets(&self) -> impl Iterator<Item = NetId> + use<> {
        let Source { aco, acic, .. } = self.source;
        let looks = self.select.comparator || acic.is_some();
        looks.then_some(aco).into_iter().chain(acic)
    }

    /// The nets to look at again when they change.
    pub fn watched(&self, cx: &BusCx) -> impl Iterator<Item = NetId> + use<> {
        self.may_be_on_pin()
            .then(|| cx.nets.input_net(self.source.pin))
            .into_iter()
            .chain(self.nets())
    }

    /// The next edge after `cycle`, up to which it has run, at which it has
    /// something to do.
    pub fn next_wake(&self, cycle: u64, cx: &BusCx) -> Option<u64> {
        let behind = self.may_be_on_pin() && changed_since(cx, self.source.pin, cycle)
            || self.nets().any(|net| net_changed_since(cx, net, cycle));
        let next = (behind || self.is_moved).then_some(cycle + 1);
        let passes = self.passes_at().filter(|&at| at > cycle);
        next.into_iter().chain(passes).min()
    }
}
