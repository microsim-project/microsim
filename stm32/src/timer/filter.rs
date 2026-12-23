//! The digital filters of TIx, ETR and the break inputs (RM0490 rev 6 sections
//! 17.4.20, 18.4.3 and 18.4.7).
//!
//! A filter samples its input at CK_INT, or at a part of fDTS, which CKD
//! divides from CK_INT, and "N consecutive events are needed to validate a
//! transition on the output". The output changes at the Nth sample in a row
//! with the new level. A sample at a cycle has the level from before it, as a
//! flip-flop does, so a change is in the next sample. With the filter off,
//! every change passes at once if CKD is 00, and else at the next sample at
//! fDTS. A break input without a filter passes at once in either case.
// TODO: measure on hardware the phase of the samples (the model: the cycles
// that the sampling period divides), and whether the output changes with the
// Nth sample or later.

use super::*;

/// How a filter samples: every `period` HCLK cycles, `count` samples in a row.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct Sampling {
    period: u64,
    count: u64,
}

impl Sampling {
    /// Every change passes at once.
    pub(super) const DIRECT: Sampling = Sampling { period: 1, count: 1 };

    /// The sampling for `bits`, ICxF, ETF or BKF, with CKD as in `cr1`, and
    /// with `ck_int` HCLK cycles per timer clock cycle.
    pub(super) fn new(bits: u32, cr1: u32, ck_int: u64) -> Self {
        let dts = ck_int << ((cr1 & CKD) >> 8);
        let (period, count) = match bits {
            0b0000 if cr1 & CKD == 0 => return Sampling::DIRECT,
            0b0000 => (dts, 1),
            0b0001 => (ck_int, 2),
            0b0010 => (ck_int, 4),
            0b0011 => (ck_int, 8),
            0b0100 => (dts * 2, 6),
            0b0101 => (dts * 2, 8),
            0b0110 => (dts * 4, 6),
            0b0111 => (dts * 4, 8),
            0b1000 => (dts * 8, 6),
            0b1001 => (dts * 8, 8),
            0b1010 => (dts * 16, 5),
            0b1011 => (dts * 16, 6),
            0b1100 => (dts * 16, 8),
            0b1101 => (dts * 32, 5),
            0b1110 => (dts * 32, 6),
            _ => (dts * 32, 8),
        };
        Sampling { period, count }
    }
}

/// A filter, by the levels of its input and its output.
#[derive(Clone, Debug)]
pub(super) struct Filter {
    /// The level of the input, and the cycle from which it has it.
    input: Level,
    since: u64,
    output: Level,
    /// A level other than the output's that the last samples had, and the cycle
    /// of the first of them.
    run: Option<(Level, u64)>,
    /// The cycle at which the output takes the input's level if that stays.
    pub(super) due: Option<u64>,
    /// The cycle up to which the input has been followed.
    followed: u64,
}

impl Filter {
    /// A filter that has had `level` for long.
    pub(super) fn new(level: Level) -> Self {
        Filter { input: level, since: 0, output: level, run: None, due: None, followed: 0 }
    }

    /// The changes of the output up to cycle `now`, by cycle, for the input's
    /// `changes` since the last call.
    ///
    /// `started` is the cycle with which the clock last started after a stop.
    /// Of the changes that it finds over, a filter sees only the level they
    /// left.
    pub(super) fn follow(
        &mut self,
        changes: impl Iterator<Item = (u64, Level)>,
        now: u64,
        sampling: Sampling,
        started: u64,
    ) -> Vec<(u64, Level)> {
        let mut passed = Vec::new();
        let mut changes = changes.peekable();
        while let Some((cycle, level)) = changes.next() {
            let missed = |next: &(u64, Level)| next.0 == started;
            if cycle == started && (changes.peek().is_some_and(missed) || level == self.input) {
                continue;
            }
            if sampling == Sampling::DIRECT {
                passed.push((cycle, level));
                *self = Filter::new(level);
                continue;
            }
            self.pass(cycle, sampling, &mut passed);
            let first = self.first(sampling);
            if first <= cycle {
                // Samples saw the level that ends here.
                self.run = match self.run {
                    _ if self.input == self.output => None,
                    Some((level, start)) if level == self.input => Some((level, start)),
                    _ => Some((self.input, first)),
                };
            }
            (self.input, self.since) = (level, cycle);
        }
        self.pass(now, sampling, &mut passed);
        self.due = self.transition(sampling);
        self.followed = now;
        passed
    }

    /// The cycle of the first sample that has the input's level.
    fn first(&self, sampling: Sampling) -> u64 {
        (self.since + 1).next_multiple_of(sampling.period)
    }

    /// The cycle at which the output takes the input's level, if it differs.
    fn transition(&self, sampling: Sampling) -> Option<u64> {
        if self.input == self.output {
            return None;
        }
        let first = match self.run {
            Some((level, start)) if level == self.input => start,
            _ => self.first(sampling),
        };
        Some(first + (sampling.count - 1) * sampling.period)
    }

    /// Let the output take the input's level if it does by cycle `now`.
    fn pass(&mut self, now: u64, sampling: Sampling, passed: &mut Vec<(u64, Level)>) {
        if let Some(at) = self.transition(sampling)
            && at <= now
        {
            // A setting that shortens the filter lets a level pass that has
            // been there for long, now at the earliest.
            passed.push((at.max(self.followed), self.input));
            (self.output, self.run) = (self.input, None);
        }
    }
}
