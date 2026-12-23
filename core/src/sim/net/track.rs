//! Tracks: what a net has carried, or an input has read, since it was added.

use std::iter::successors;
use std::ops::{Bound, Range, RangeBounds};

use super::wave::{Half, Wave};
use super::{Level, Time};

const PS: Time = Time::from_ps(1);

/// A change of a net's level.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Change {
    pub time: Time,
    /// The level before.
    pub from: Level,
    /// The level from `time` on.
    pub to: Level,
}

/// How far a reader has read a net's changes, or an input's: up to a time,
/// and the level it read there. See [`Nets::changes_since`] and
/// [`Nets::reading_changes_since`].
///
/// [`Nets::changes_since`]: super::Nets::changes_since
/// [`Nets::reading_changes_since`]: super::Nets::reading_changes_since
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cursor {
    pub(super) time: Time,
    pub(super) level: Level,
}

impl Cursor {
    /// A cursor that has read nothing: only that a net floats before
    /// anything drives it. A net driven at time zero has a change for it
    /// there.
    pub const START: Cursor = Cursor { time: Time::ZERO, level: Level::Floating };

    /// The time it has read up to.
    pub fn time(self) -> Time {
        self.time
    }
}

/// The waves that nets and inputs have had. Before its first, as before an
/// input was registered, one is floating, as it was from time zero.
pub(super) struct Track {
    /// The level at the start of each wave, with that time, oldest first.
    /// Never empty. No two in a row are the same wave.
    entries: Vec<(Time, Level)>,
    /// The entries that are clocks, once there was one. Hardly any track has
    /// any, so the others stay lists of levels, which are quick to read.
    clocks: Option<Box<Clocks>>,
}

/// Waves that are clocks, by the index of their entry.
#[derive(Default)]
struct Clocks(Vec<(usize, Wave)>);

impl Track {
    pub fn new(time: Time, wave: Wave) -> Track {
        let mut track = Track { entries: Vec::new(), clocks: None };
        track.push(time, wave);
        track
    }

    fn push(&mut self, time: Time, wave: Wave) {
        if let Wave::Clock { .. } = wave {
            self.clocks.get_or_insert_default().0.push((self.entries.len(), wave));
        }
        self.entries.push((time, wave.at(time)));
    }

    fn pop(&mut self) {
        self.entries.pop();
        if let Some(clocks) = &mut self.clocks {
            clocks.0.pop_if(|&mut (entry, _)| entry == self.entries.len());
        }
    }

    /// When the first entry was, with which it was added.
    pub fn start(&self) -> Time {
        self.entries[0].0
    }

    /// The last wave, and since when.
    pub fn last(&self) -> (Time, Wave) {
        let entry = self.entries.len() - 1;
        let (time, level) = self.entries[entry];
        (time, if self.clocks.is_none() { Wave::Steady(level) } else { self.wave(entry) })
    }

    /// The level in `half` of the period of the last wave, if it is a clock.
    pub fn level_in(&self, half: Half) -> Level {
        self.last().1.in_half(half)
    }

    /// The level at `now`, which is not before the last wave began.
    #[inline]
    pub fn level(&self, now: Time) -> Level {
        match self.clocks {
            None => self.entries[self.entries.len() - 1].1,
            Some(_) => self.clocked_level(now),
        }
    }

    #[cold]
    fn clocked_level(&self, now: Time) -> Level {
        let (since, wave) = self.last();
        wave.at(now.max(since))
    }

    fn wave(&self, entry: usize) -> Wave {
        let clocks = self.clocks.as_ref().map_or(&[][..], |clocks| &clocks.0);
        match clocks.binary_search_by_key(&entry, |&(entry, _)| entry) {
            Ok(index) => clocks[index].1,
            Err(_) => Wave::Steady(self.entries[entry].1),
        }
    }

    /// The wave it carries at `time`, with the times from which and until which
    /// it does.
    pub fn wave_at(&self, time: Time) -> (Range<Time>, Wave) {
        let next = self.entries.partition_point(|&(since, _)| since <= time);
        let end = self.entries.get(next).map_or(Time::MAX, |&(since, _)| since);
        match next.checked_sub(1) {
            None => (Time::ZERO..end, Wave::Steady(Level::Floating)),
            Some(entry) => (self.entries[entry].0..end, self.wave(entry)),
        }
    }

    /// Note that it carries `wave` from `time` on. Several at one instant leave
    /// one entry.
    pub fn note(&mut self, wave: Wave, time: Time) {
        let (last_time, last) = self.last();
        if wave == last {
            return;
        }
        if time == last_time {
            self.pop();
            if !self.entries.is_empty() && self.last().1 == wave {
                return;
            }
        }
        self.push(time, wave);
    }

    /// Have the last wave be `wave`, since when it began.
    pub fn put_right(&mut self, wave: Wave) {
        let (time, _) = self.last();
        self.pop();
        self.push(time, wave);
    }

    pub fn level_at(&self, time: Time) -> Level {
        if self.clocks.is_some() {
            let after = self.entries.partition_point(|&(since, _)| since <= time);
            return after.checked_sub(1).map_or(Level::Floating, |entry| self.wave(entry).at(time));
        }
        // Lookups are almost always near the end.
        let found = self.entries.iter().rev().find(|&&(since, _)| since <= time);
        found.map_or(Level::Floating, |&(_, level)| level)
    }

    pub fn level_before(&self, time: Time) -> Level {
        match self.entries.partition_point(|&(since, _)| since < time) {
            // Nothing before time zero: what it starts with there.
            0 if self.start() == Time::ZERO => self.entries[0].1,
            0 => Level::Floating,
            index if self.clocks.is_none() => self.entries[index - 1].1,
            index => self.wave(index - 1).at(time - PS),
        }
    }

    /// The stretch of one level that it is in at `time`: when it began, and the
    /// level.
    pub fn stretch_at(&self, time: Time) -> (Time, Level) {
        if time < self.start() {
            return (Time::ZERO, Level::Floating);
        }
        self.changes_in(..=time)
            .next_back()
            .map_or(self.entries[0], |change| (change.time, change.to))
    }

    /// The stretches up to `time`, newest first. There is always one, and the
    /// last is the one it was added with.
    pub fn stretches(&self, time: Time) -> impl Iterator<Item = (Time, Level)> + use<'_> {
        let start = self.start();
        successors(Some(self.stretch_at(time.max(start))), move |&(since, _)| {
            (since > start).then(|| self.stretch_at(since - PS))
        })
    }

    /// The changes at times in `range`. The first level is not one.
    pub fn changes_in(&self, range: impl RangeBounds<Time>) -> Changes<'_> {
        if self.clocks.is_some() {
            return Changes {
                entries: &[],
                first: 0,
                end: 0,
                clocks: Some(Window::of(self, range)),
            };
        }
        let first = match range.start_bound() {
            Bound::Included(&from) => self.entries.partition_point(|&(time, _)| time < from),
            Bound::Excluded(&from) => self.entries.partition_point(|&(time, _)| time <= from),
            Bound::Unbounded => 0,
        };
        let end = match range.end_bound() {
            Bound::Included(&to) => self.entries.partition_point(|&(time, _)| time <= to),
            Bound::Excluded(&to) => self.entries.partition_point(|&(time, _)| time < to),
            Bound::Unbounded => self.entries.len(),
        };
        let first = first.max(1);
        Changes { entries: &self.entries, first, end: end.max(first), clocks: None }
    }

    pub fn changes_since(
        &self,
        cursor: &mut Cursor,
        now: Time,
    ) -> impl DoubleEndedIterator<Item = Change> + use<'_> {
        // A cursor from before the first entry reads that entry as a change.
        let Cursor { time, level } = *cursor;
        let time = time.max(self.start());
        let late = self.level_at(time);
        let late = (late != level).then_some(Change { time, from: level, to: late });
        let until = now.max(time);
        *cursor = Cursor { time: until, level: self.level_at(until) };
        late.into_iter().chain(self.changes_in((Bound::Excluded(time), Bound::Included(now))))
    }

    /// Every level, with the time it began. Panics if any was a clock's.
    pub fn list(&self) -> &[(Time, Level)] {
        assert!(
            self.clocks.is_none(),
            "a net that carried a clock has no list of its levels: read its changes in a range"
        );
        &self.entries
    }

    /// The change that begins `entry`, if its level differs from the one
    /// before.
    fn change_into(&self, entry: usize) -> Option<Change> {
        let (time, to) = self.entries[entry];
        let from = self.wave(entry.checked_sub(1)?).at(time - PS);
        (from != to).then_some(Change { time, from, to })
    }

    /// The first change at or after `from`.
    fn change_from(&self, from: Time) -> Option<Change> {
        let mut entry = match self.entries.partition_point(|&(since, _)| since < from) {
            0 => 0,
            // One that goes on at `from`, which may have an edge then.
            index => {
                if let Some(change) = self.edge_from(index - 1, from) {
                    return Some(change);
                }
                index
            }
        };
        while entry < self.entries.len() {
            let after = self.entries[entry].0 + PS;
            let change = self.change_into(entry).or_else(|| self.edge_from(entry, after));
            if change.is_some() {
                return change;
            }
            entry += 1;
        }
        None
    }

    /// The first edge at or after `from` of the wave of `entry`, which began
    /// before.
    fn edge_from(&self, entry: usize, from: Time) -> Option<Change> {
        let wave = self.wave(entry);
        let time = wave.clock()?.edge_after(from - PS)?;
        let ends = self.entries.get(entry + 1);
        (ends.is_none_or(|&(end, _)| time < end)).then(|| edge(wave, time))
    }

    /// The last change at or before `to`.
    fn change_until(&self, to: Time) -> Option<Change> {
        let mut to = to;
        for entry in (0..self.entries.partition_point(|&(since, _)| since <= to)).rev() {
            let (since, _) = self.entries[entry];
            let wave = self.wave(entry);
            if let Some(time) = wave.clock().and_then(|clock| clock.edge_at_or_before(to))
                && time > since
            {
                return Some(edge(wave, time));
            }
            if let Some(change) = self.change_into(entry) {
                return Some(change);
            }
            to = since.max(PS) - PS;
        }
        None
    }

    /// Whether it carries a clock from its last entry on.
    fn runs(&self) -> bool {
        self.last().1.clock().is_some()
    }
}

/// The edge of `wave`, a clock, at `time`.
fn edge(wave: Wave, time: Time) -> Change {
    Change { time, from: wave.at(time - PS), to: wave.at(time) }
}

/// The changes of a net's level in a stretch of time, oldest first: see
/// [`Nets::changes_in`](super::Nets::changes_in).
///
/// Those of a net that carries a clock are worked out as they are taken, and
/// without an end to the stretch they never end.
#[derive(Clone, Debug)]
pub struct Changes<'a> {
    entries: &'a [(Time, Level)],
    /// The indices into `entries` of the changes not yet taken, from the front
    /// and from the back. `first` is at least 1.
    first: usize,
    end: usize,
    /// The changes instead, of a net that has carried a clock. Beside the
    /// others rather than one of two kinds, as chips read the changes of their
    /// pins all the time, and hardly ever a clock's.
    clocks: Option<Window<'a>>,
}

impl Changes<'_> {
    fn at(&self, index: usize) -> Change {
        let (time, to) = self.entries[index];
        Change { time, from: self.entries[index - 1].1, to }
    }
}

/// The changes of a track with clocks that are not yet taken.
#[derive(Clone)]
struct Window<'a> {
    track: &'a Track,
    /// The first and the last time at which there may be some, or `None` if
    /// there are none left.
    times: Option<(Time, Time)>,
    /// Whether it has no end and the track runs on.
    endless: bool,
}

impl std::fmt::Debug for Window<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Window").field("times", &self.times).finish_non_exhaustive()
    }
}

impl<'a> Window<'a> {
    fn of(track: &'a Track, range: impl RangeBounds<Time>) -> Window<'a> {
        let later = |time: Time| time.as_ps().checked_add(1).map(Time::from_ps);
        let earlier = |time: Time| time.as_ps().checked_sub(1).map(Time::from_ps);
        let from = match range.start_bound() {
            Bound::Included(&from) => Some(from),
            Bound::Excluded(&from) => later(from),
            Bound::Unbounded => Some(Time::ZERO),
        };
        let to = match range.end_bound() {
            Bound::Included(&to) => Some(to),
            Bound::Excluded(&to) => earlier(to),
            Bound::Unbounded => Some(Time::MAX),
        };
        // Nothing changes at or before the first entry.
        let from = from.map(|from| from.max(track.start() + PS));
        let endless = matches!(range.end_bound(), Bound::Unbounded) && track.runs();
        Window { track, times: from.zip(to), endless }
    }

    /// The first change left, or the last.
    fn take(&mut self, back: bool) -> Option<Change> {
        let (from, to) = self.times.take().filter(|(from, to)| from <= to)?;
        let change = if back { self.track.change_until(to) } else { self.track.change_from(from) };
        let change = change.filter(|change| (from..=to).contains(&change.time))?;
        self.times = if back {
            Some((from, change.time - PS))
        } else {
            (change.time < Time::MAX).then(|| (change.time + PS, to))
        };
        Some(change)
    }
}

impl Iterator for Changes<'_> {
    type Item = Change;

    fn next(&mut self) -> Option<Change> {
        if self.first < self.end {
            self.first += 1;
            return Some(self.at(self.first - 1));
        }
        self.clocks.as_mut()?.take(false)
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        let len = self.end - self.first;
        (len, self.clocks.is_none().then_some(len))
    }
}

/// From the last change on back.
///
/// # Panics
///
/// If the net carries a clock now and the stretch has no end, as there is no
/// last change then.
impl DoubleEndedIterator for Changes<'_> {
    fn next_back(&mut self) -> Option<Change> {
        if self.first < self.end {
            self.end -= 1;
            return Some(self.at(self.end));
        }
        let window = self.clocks.as_mut()?;
        assert!(!window.endless, "a clock that runs has no last change: say up to when");
        window.take(true)
    }
}

#[cfg(test)]
mod tests {
    use Level::{Floating, High, Low, Unknown};

    use super::super::Square;
    use super::*;
    use crate::units::Frequency;

    const NS: fn(u64) -> Time = Time::from_ns;

    /// 100 MHz that rises at `from` ns: an edge every 5 ns.
    fn clock(from: u64, high: Level, low: Level) -> Wave {
        let clock = Square::new(Frequency::from_mhz(100), NS(from));
        Wave::Clock { clock, high, low }
    }

    /// A clock on a net from 10 ns, high at once, and off again at 28 ns, in
    /// the middle of a high half, when the net stays high until 40 ns.
    fn burst() -> Track {
        let mut track = Track::new(NS(0), Wave::Steady(Low));
        track.note(clock(0, High, Low), NS(10));
        track.note(Wave::Steady(High), NS(23));
        track.note(Wave::Steady(Low), NS(40));
        track
    }

    fn times(changes: impl Iterator<Item = Change>) -> Vec<(u64, Level, Level)> {
        changes.map(|change| (change.time.as_ps() / 1_000, change.from, change.to)).collect()
    }

    #[test]
    fn a_track_has_a_wave_at_each_time() {
        let (track, square) = (burst(), clock(0, High, Low));
        let at = |ns| {
            let (times, wave) = track.wave_at(NS(ns));
            (times.start, times.end, wave)
        };
        assert_eq!(at(0), (NS(0), NS(10), Wave::Steady(Low)));
        assert_eq!(at(10), (NS(10), NS(23), square));
        assert_eq!(at(22), (NS(10), NS(23), square));
        assert_eq!(at(23), (NS(23), NS(40), Wave::Steady(High)));
        assert_eq!(at(99), (NS(40), Time::MAX, Wave::Steady(Low)));
        let late = Track::new(NS(5), square);
        assert_eq!(late.wave_at(NS(4)), (NS(0)..NS(5), Wave::Steady(Floating)));
    }

    const BURST: [(u64, Level, Level); 4] =
        [(10, Low, High), (15, High, Low), (20, Low, High), (40, High, Low)];

    #[test]
    fn a_clock_s_edges_are_changes_from_either_end() {
        let track = burst();
        assert_eq!(times(track.changes_in(..)), BURST);
        let mut back = times(track.changes_in(..).rev());
        back.reverse();
        assert_eq!(back, BURST);
        let mut both = track.changes_in(..);
        let ends = [both.next(), both.next_back(), both.next(), both.next_back(), both.next()];
        assert_eq!(times(ends.into_iter().flatten()), [BURST[0], BURST[3], BURST[1], BURST[2]]);
    }

    #[test]
    fn a_range_takes_the_edges_at_its_ends_as_it_says() {
        let track = burst();
        assert_eq!(times(track.changes_in(NS(15)..NS(20))), BURST[1..2]);
        assert_eq!(times(track.changes_in(NS(15)..=NS(20))), BURST[1..3]);
        assert_eq!(
            times(track.changes_in((Bound::Excluded(NS(15)), Bound::Unbounded))),
            BURST[2..]
        );
        assert_eq!(times(track.changes_in(NS(21)..NS(40)).rev()), []);
        assert_eq!(times(track.changes_in(..NS(0))), []);
    }

    #[test]
    fn levels_and_stretches_follow_a_clock() {
        let track = burst();
        let levels = [0, 9, 10, 14, 15, 19, 20, 25, 39, 40];
        let at = levels.map(|time| track.level_at(NS(time)));
        assert_eq!(at, [Low, Low, High, High, Low, Low, High, High, High, Low]);
        let before = [0, 10, 15, 20, 40].map(|time| track.level_before(NS(time)));
        assert_eq!(before, [Low, Low, High, Low, High]);
        assert_eq!(track.stretch_at(NS(30)), (NS(20), High), "high on past the clock's end");
        let stretches = [(NS(20), High), (NS(15), Low), (NS(10), High), (NS(0), Low)];
        assert_eq!(track.stretches(NS(39)).collect::<Vec<_>>(), stretches);
    }

    #[test]
    fn a_track_added_late_floats_before_it() {
        let track = Track::new(NS(5), Wave::Steady(High));
        assert_eq!([3, 5, 6].map(|ns| track.level_before(NS(ns))), [Floating, Floating, High]);
    }

    #[test]
    fn the_changes_of_levels_say_how_many_they_are() {
        let mut track = Track::new(NS(0), Wave::Steady(Low));
        track.note(Wave::Steady(High), NS(10));
        track.note(Wave::Steady(Low), NS(20));
        assert_eq!(track.changes_in(..).size_hint(), (2, Some(2)));
        assert_eq!(burst().changes_in(..).size_hint(), (0, None));
    }

    /// A clock whose edges fall on the picoseconds that end with the last.
    #[test]
    fn an_edge_at_the_end_of_time_is_the_last_change() {
        let to_end = Time::MAX.as_ps() % 5_000;
        let clock = Square::new(Frequency::from_mhz(100), Time::from_ps(to_end));
        let track = Track::new(NS(0), Wave::Clock { clock, high: High, low: Low });
        let changes: Vec<Change> = track.changes_in(Time::MAX - NS(5)..).collect();
        let times: Vec<Time> = changes.iter().map(|change| change.time).collect();
        assert_eq!(times, [Time::MAX - NS(5), Time::MAX]);
    }

    #[test]
    fn the_changes_of_a_clock_show_what_is_left_of_them() {
        let track = burst();
        let mut changes = track.changes_in(NS(12)..NS(30));
        changes.next();
        let debug = format!("{changes:?}");
        assert!(
            debug.contains("Window { times: Some((Time(15001), Time(29999))), .. }"),
            "{debug}"
        );
    }

    #[test]
    fn a_clock_that_starts_low_has_no_change_from_low() {
        let mut track = Track::new(NS(0), Wave::Steady(Low));
        track.note(clock(0, High, Low), NS(6));
        assert_eq!(times(track.changes_in(..NS(20))), [(10, Low, High), (15, High, Low)]);
        assert_eq!(track.stretch_at(NS(8)), (NS(0), Low));
    }

    #[test]
    fn a_clock_gives_way_to_another_at_once() {
        let mut track = Track::new(NS(0), clock(0, High, Low));
        track.note(clock(2, High, Unknown), NS(12));
        let changes = times(track.changes_in(..NS(25)));
        assert_eq!(
            changes,
            [(5, High, Low), (10, Low, High), (17, High, Unknown), (22, Unknown, High)]
        );
    }

    #[test]
    fn waves_that_pass_within_an_instant_leave_no_trace() {
        let mut track = Track::new(NS(0), clock(0, High, Low));
        track.note(Wave::Steady(Floating), NS(12));
        track.note(clock(0, High, Low), NS(12));
        assert_eq!(track.last(), (NS(0), clock(0, High, Low)));
        assert_eq!(track.clocks.unwrap().0.len(), 1);
    }

    #[test]
    fn a_cursor_reads_each_edge_once() {
        let track = burst();
        let mut cursor = Cursor { time: NS(0), level: Low };
        let mut read = Vec::new();
        for now in [3, 10, 12, 20, 20, 50] {
            read.extend(times(track.changes_since(&mut cursor, NS(now))));
        }
        assert_eq!(read, BURST);
    }

    #[test]
    #[should_panic(expected = "a clock that runs has no last change")]
    fn the_last_change_of_a_running_clock_needs_a_time() {
        let track = Track::new(NS(0), clock(0, High, Low));
        track.changes_in(..).next_back();
    }

    #[test]
    #[should_panic(expected = "a net that carried a clock has no list of its levels")]
    fn a_clock_has_no_list_of_levels() {
        burst().list();
    }
}
