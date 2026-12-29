//! The inputs of the STM32U5's LPTIMs: Input1 and Input2, the external trigger
//! and the input captures (RM0456 rev 7 sections 58.4.3 and 58.4.5).
//!
//! The kernel clock samples Input1 and Input2 (section 58.4.12), so that a
//! change that is over by its next edge is not seen. Without a filter "any
//! trigger active level change is considered as a valid trigger", however
//! short, and any change of an input capture's input likewise. A filter wants
//! 2, 4 or 8 samples in a row with the new level.
//!
//! A sample at an edge of the clock has the level from before that edge, as a
//! flip-flop does.

use microsim_core::Finding;
use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;
use microsim_core::sim::net::{Cursor, Level, NetId};

/// What an input does.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Role {
    Input1,
    Input2,
    Trigger,
    /// The input capture of a channel, by its index.
    Capture(usize),
}

/// The level of an input that the kernel clock samples, and its filter.
#[derive(Clone, Copy, Debug)]
struct Sampler {
    /// The level that has passed.
    passed: bool,
    /// The input's level, and the first edge that samples it.
    input: bool,
    from: u64,
    /// The first of the samples in a row that differ from `passed`, up to
    /// `from`.
    run: Option<u64>,
}

impl Sampler {
    fn new(level: bool) -> Self {
        Sampler { passed: level, input: level, from: 0, run: None }
    }

    /// From the edge `edge` on, the samples have `level`.
    fn change(&mut self, edge: u64, level: bool) {
        if edge > self.from {
            let differs = self.input != self.passed;
            self.run = differs.then(|| self.run.unwrap_or(self.from));
            self.from = edge;
        }
        self.input = level;
    }

    /// The edge of the last of `count` samples in a row with another level, if
    /// the input keeps it.
    fn due(&self, count: u64) -> Option<u64> {
        let first = self.run.unwrap_or(self.from);
        (self.input != self.passed).then_some(first + count - 1)
    }

    /// Let the input's level pass if it does by the edge `last`.
    fn pass(&mut self, last: u64, count: u64) -> Option<(u64, bool)> {
        let edge = self.due(count).filter(|&edge| edge <= last)?;
        (self.passed, self.run) = (self.input, None);
        Some((edge, self.passed))
    }
}

/// An input that the LPTIM follows.
#[derive(Clone, Debug)]
pub(super) struct Input {
    pub(super) role: Role,
    pub(super) net: NetId,
    /// Whether it is always at a level, so that an unclear one is a finding.
    driven: bool,
    seen: Cursor,
    /// Its level at the last change followed. An unclear one reads as low.
    level: bool,
    /// How many samples in a row a level takes to pass.
    samples: u64,
    sampler: Sampler,
}

/// Which input to follow, and how.
#[derive(Clone, Copy, Debug)]
pub(super) struct Wanted {
    pub(super) role: Role,
    pub(super) net: NetId,
    pub(super) driven: bool,
    pub(super) samples: u64,
}

/// A level that has passed the filter of an input.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Passed {
    pub(super) edge: u64,
    pub(super) role: Role,
    pub(super) high: bool,
}

impl Input {
    /// Follow an input from now on, whose level now is no change.
    pub(super) fn new(wanted: Wanted, cx: &mut BusCx) -> Self {
        let Wanted { role, net, driven, samples } = wanted;
        let now = cx.time();
        let seen = cx.nets.cursor(net, now);
        let mut input =
            Input { role, net, driven, seen, level: false, samples, sampler: Sampler::new(false) };
        input.level = input.read(cx.nets.level_at(net, now), now, cx);
        input.sampler = Sampler::new(input.level);
        input
    }

    /// Whether it is what `wanted` asks for.
    pub(super) fn is(&self, wanted: &Wanted) -> bool {
        (self.role, self.net, self.samples) == (wanted.role, wanted.net, wanted.samples)
    }

    /// Whether `level` is high. An unclear one is a finding where
    /// there always is one.
    fn read(&self, level: Level, time: Time, cx: &mut BusCx) -> bool {
        if self.driven
            && let Some(finding) = Finding::unclear_input(level, self.net, time, "an LPTIM input")
        {
            cx.report(finding);
        }
        level == Level::High
    }

    /// The changes up to `now` since the last call, each between low and high.
    pub(super) fn changes(&mut self, now: Time, cx: &mut BusCx) -> Vec<(Time, bool)> {
        let changes: Vec<_> = cx.nets.changes_since(self.net, &mut self.seen, now).collect();
        let mut seen = Vec::new();
        for change in changes {
            let high = self.read(change.to, change.time, cx);
            if std::mem::replace(&mut self.level, high) != high {
                seen.push((change.time, high));
            }
        }
        seen
    }

    /// The input is `high` for the samples from the edge `edge` on. What passes
    /// before that, or at once, joins `passed`.
    pub(super) fn change(&mut self, edge: u64, high: bool, passed: &mut Vec<Passed>) {
        let sampled = matches!(self.role, Role::Input1 | Role::Input2);
        if self.samples == 1 && !sampled {
            passed.push(Passed { edge, role: self.role, high });
        } else {
            self.pass(edge.saturating_sub(1), passed);
            self.sampler.change(edge, high);
        }
    }

    /// What passes up to the edge `last` joins `passed`.
    pub(super) fn pass(&mut self, last: u64, passed: &mut Vec<Passed>) {
        if let Some((edge, high)) = self.sampler.pass(last, self.samples) {
            passed.push(Passed { edge, role: self.role, high });
        }
    }

    /// The edge at which a level next passes if the input keeps it.
    pub(super) fn due(&self) -> Option<u64> {
        self.sampler.due(self.samples)
    }

    /// The level that has passed.
    pub(super) fn is_high(&self) -> bool {
        self.sampler.passed
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What passes of `changes`, by the edges that first sample them, by the
    /// edge 100.
    fn passed(count: u64, changes: &[(u64, bool)]) -> Vec<(u64, bool)> {
        let mut sampler = Sampler::new(false);
        let mut passed = Vec::new();
        for &(edge, level) in changes {
            passed.extend(sampler.pass(edge - 1, count));
            sampler.change(edge, level);
        }
        passed.extend(sampler.pass(100, count));
        passed
    }

    /// RM0456 rev 7 figure 738: with two consecutive samples, the output
    /// changes with the second, and a level of one sample is filtered.
    #[test]
    fn a_filter_wants_samples_in_a_row() {
        assert_eq!(passed(2, &[(3, true), (9, false)]), [(4, true), (10, false)]);
        assert_eq!(passed(2, &[(3, true), (4, false)]), []);
        assert_eq!(passed(2, &[(3, true), (4, false), (5, true)]), [(6, true)]);
        assert_eq!(passed(8, &[(3, true), (10, false)]), []);
        assert_eq!(passed(8, &[(3, true), (11, false)]), [(10, true), (18, false)]);
    }

    /// RM0456 rev 7 section 58.4.12: Input1 "is sampled with the internal
    /// clock".
    #[test]
    fn a_change_between_two_samples_is_not_seen() {
        assert_eq!(passed(1, &[(3, true), (3, false)]), []);
        assert_eq!(passed(4, &[(3, true), (5, false), (5, true)]), [(6, true)]);
        assert_eq!(passed(1, &[(3, true), (4, false)]), [(3, true), (4, false)]);
        let twice = [(3, true), (5, false), (5, true), (6, false), (6, true)];
        assert_eq!(passed(4, &twice), [(6, true)]);
    }
}
