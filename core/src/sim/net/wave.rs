//! Waves: what a net carries over a stretch of time, a level or a clock.

use super::{Level, Time};
use crate::units::Frequency;

const PS_PER_SECOND: u128 = 1_000_000_000_000;

/// A clock on a net: a square wave, high for the first half of each period
/// and low for the second, and low before its first rising edge.
///
/// It has no edges of its own to process. They are at times that follow from
/// its frequency, and are worked out where somebody looks. A
/// driver puts one on a net with [`Drive::Clock`](super::Drive::Clock).
///
/// Its rising edges are where those of a [`Clock`](crate::sim::Clock) of the
/// same frequency are, to the picosecond, if the two begin together.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Square {
    frequency: Frequency,
    divider: u32,
    /// The time of its first rising edge, from which the others are counted.
    from: Time,
}

/// One half of a clock's period.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Half {
    High,
    Low,
}

impl Square {
    /// A clock of `frequency` whose first rising edge is at `from`. That may be
    /// long past when it is put on a net, or still to come: the clock is low
    /// until then.
    ///
    /// # Panics
    ///
    /// If the frequency is zero or more than 500 GHz, whose half period is a
    /// picosecond.
    pub fn new(frequency: Frequency, from: Time) -> Square {
        let hz = u128::from(frequency.as_hz());
        assert!(hz > 0 && 2 * hz <= PS_PER_SECOND, "a clock of {frequency}");
        Square { frequency, divider: 1, from }
    }

    /// The clock whose every period is `divider` periods of this one, from the
    /// same rising edge on.
    ///
    /// # Panics
    ///
    /// If `divider` is zero, or the two dividers together leave 32 bits.
    #[must_use]
    pub fn divided_by(self, divider: u32) -> Square {
        let divider = self.divider.checked_mul(divider).filter(|&divider| divider > 0);
        Square { divider: divider.expect("a clock's divider is out of range"), ..self }
    }

    /// The frequency, which is this over [`Square::divider`].
    pub fn frequency(self) -> Frequency {
        self.frequency
    }

    /// What the frequency is divided by.
    pub fn divider(self) -> u32 {
        self.divider
    }

    /// Its frequency over its divider in hertz, if that is a whole number.
    pub fn hz(self) -> Option<u64> {
        let (hz, divider) = (self.frequency.as_hz(), u64::from(self.divider));
        hz.is_multiple_of(divider).then(|| hz / divider)
    }

    /// The time of its first rising edge, from which the others follow.
    pub fn from(self) -> Time {
        self.from
    }

    /// Two edges' time as a fraction: the picoseconds of `.0` edges are `.1`.
    fn edge(self) -> (u128, u128) {
        (2 * u128::from(self.frequency.as_hz()), u128::from(self.divider) * PS_PER_SECOND)
    }

    /// The last edge at or before `time`, counting from the rising edge at
    /// [`Square::from`]: even ones rise. Before that, it is -1.
    fn last_edge(self, time: Time) -> i64 {
        let Some(since) = time.as_ps().checked_sub(self.from.as_ps()) else { return -1 };
        let (edges, ps) = self.edge();
        // Edge n is at n * ps / edges, rounded down.
        (((u128::from(since) + 1) * edges - 1) / ps) as i64
    }

    /// When edge `edge` is, unless it is after all time, or before the first.
    fn time_of(self, edge: i64) -> Option<Time> {
        let (edges, ps) = self.edge();
        let since = u64::try_from(u128::try_from(edge).ok()? * ps / edges).ok()?;
        self.from.as_ps().checked_add(since).map(Time::from_ps)
    }

    /// The shortest time between two of its edges, half a period to the
    /// picosecond.
    pub fn half_period(self) -> Time {
        let (edges, ps) = self.edge();
        Time::from_ps(u64::try_from(ps / edges).unwrap_or(u64::MAX))
    }

    /// The first rising edge at or after `time`, unless it is after all time.
    pub fn rise_at_or_after(self, time: Time) -> Option<Time> {
        if time <= self.from {
            return Some(self.from);
        }
        // The last edge before `time`, and the first rising one after that.
        let last = self.last_edge(time - Time::from_ps(1));
        self.time_of((last / 2 + 1) * 2)
    }

    /// Its rising edges.
    pub fn rises(self) -> Edges {
        Edges { clock: self, which: Which::Rising }
    }

    /// The half of its period it is in at `time`.
    pub(super) fn half_at(self, time: Time) -> Half {
        if self.last_edge(time) % 2 == 0 { Half::High } else { Half::Low }
    }

    /// The first edge after `time`, unless it is after all time.
    pub(super) fn edge_after(self, time: Time) -> Option<Time> {
        self.time_of(self.last_edge(time) + 1)
    }

    /// The last edge at or before `time`, if there was one.
    pub(super) fn edge_at_or_before(self, time: Time) -> Option<Time> {
        self.time_of(self.last_edge(time))
    }

    /// How many edges there are after `from` and up to `to`.
    pub(super) fn edges_between(self, from: Time, to: Time) -> u64 {
        (self.last_edge(to.max(from)) - self.last_edge(from)) as u64
    }
}

/// The edges of a clock that go one way, up or down, or all of them.
///
/// For what counts them, which then has nothing to do at each.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Edges {
    clock: Square,
    which: Which,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Which {
    Rising,
    Falling,
    Both,
}

impl Edges {
    /// How many there are after `from` and up to `to`.
    pub fn between(self, from: Time, to: Time) -> u64 {
        self.until(to.max(from)) - self.until(from)
    }

    /// The time of the `n`-th one after `time`, counting from 1, unless it is
    /// after all time.
    pub fn nth_after(self, time: Time, n: u64) -> Option<Time> {
        let count = i64::try_from(self.until(time).checked_add(n)?).ok()?;
        self.clock.time_of(match self.which {
            Which::Rising => count.checked_mul(2)? - 2,
            Which::Falling => count.checked_mul(2)? - 1,
            Which::Both => count - 1,
        })
    }

    /// How many there are up to `time`.
    fn until(self, time: Time) -> u64 {
        // The clock's edges up to `time`, of which the first rises.
        let edges = (self.clock.last_edge(time) + 1) as u64;
        match self.which {
            Which::Rising => edges.div_ceil(2),
            Which::Falling => edges / 2,
            Which::Both => edges,
        }
    }
}

/// What a net carries, or an input reads, from a time on: one level, or two
/// that alternate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wave {
    /// One level.
    Steady(Level),
    /// The levels in the two halves of a clock's period, which differ. A net
    /// that a clock drives through a divider may be at an unknown level in one,
    /// and what a comparator reads may be the inverse of the clock.
    Clock { clock: Square, high: Level, low: Level },
}

impl Wave {
    /// The wave of a net that is at `level` of each half of `clock`, or just at
    /// `level` without one.
    pub(super) fn of(clock: Option<Square>, mut level: impl FnMut(Half) -> Level) -> Wave {
        let high = level(Half::High);
        match clock {
            None => Wave::Steady(high),
            Some(clock) => match level(Half::Low) {
                low if low == high => Wave::Steady(high),
                low => Wave::Clock { clock, high, low },
            },
        }
    }

    /// The clock, if it is one.
    pub fn clock(self) -> Option<Square> {
        match self {
            Wave::Steady(_) => None,
            Wave::Clock { clock, .. } => Some(clock),
        }
    }

    /// Its edges to `level`, high or low, if it is a clock between the two.
    pub fn edges_to(self, level: Level) -> Option<Edges> {
        let Wave::Clock { high, low, .. } = self else { return None };
        let which = if low == level { Which::Falling } else { Which::Rising };
        let edges = Edges { which, ..self.edges()? };
        (level == high || level == low).then_some(edges)
    }

    /// Its edges both ways, if it is a clock between low and high.
    pub fn edges(self) -> Option<Edges> {
        let Wave::Clock { clock, high, low } = self else { return None };
        matches!((high, low), (Level::High, Level::Low) | (Level::Low, Level::High))
            .then_some(Edges { clock, which: Which::Both })
    }

    /// The level at `time`, if it is what a net carries then.
    pub fn at(self, time: Time) -> Level {
        match self {
            Wave::Steady(level) => level,
            Wave::Clock { clock, .. } => self.in_half(clock.half_at(time)),
        }
    }

    pub(super) fn in_half(self, half: Half) -> Level {
        match (self, half) {
            (Wave::Steady(level), _)
            | (Wave::Clock { high: level, .. }, Half::High)
            | (Wave::Clock { low: level, .. }, Half::Low) => level,
        }
    }

    /// Whether it is ever at `level`.
    pub(super) fn has(self, level: Level) -> bool {
        [Half::High, Half::Low].into_iter().any(|half| self.in_half(half) == level)
    }

    /// How many edges it has after `from` and up to `to`.
    pub(super) fn edges_between(self, from: Time, to: Time) -> u64 {
        self.clock().map_or(0, |clock| clock.edges_between(from, to))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::Clock;

    fn square(hz: u64, from: Time) -> Square {
        Square::new(Frequency::from_hz(hz), from)
    }

    #[test]
    fn a_square_rises_with_a_chip_s_clock_of_its_frequency() {
        for hz in [1, 32_768, 3_333_333, 16_000_000, 133_000_000] {
            let from = Time::from_ps(12_345);
            let (square, clock) = (square(hz, from), Clock::starting(hz, from));
            for edge in (0..50).chain(1_000_000..1_000_050) {
                let time = clock.time_of_edge(edge);
                assert_eq!(square.time_of(2 * edge as i64), Some(time), "edge {edge} at {hz} Hz");
                assert_eq!(square.edge_at_or_before(time), Some(time));
                assert_eq!(square.half_at(time), Half::High);
                let falls = square.edge_after(time).unwrap();
                assert_eq!(square.half_at(falls), Half::Low);
                assert_eq!(square.half_at(falls - Time::from_ps(1)), Half::High);
                assert_eq!(square.edge_after(falls), Some(clock.time_of_edge(edge + 1)));
            }
        }
    }

    #[test]
    fn the_next_rise_is_at_a_rising_edge_or_after_it() {
        let from = Time::from_ps(12_345);
        let square = square(3_333_333, from);
        assert_eq!(square.rise_at_or_after(Time::ZERO), Some(from));
        assert_eq!(square.rise_at_or_after(from), Some(from));
        let next = square.time_of(2).unwrap();
        let fall = square.time_of(1).unwrap();
        for time in [from + Time::from_ps(1), fall, fall + Time::from_ps(1), next] {
            assert_eq!(square.rise_at_or_after(time), Some(next), "{time:?}");
        }
        assert_eq!(square.rise_at_or_after(next + Time::from_ps(1)), square.time_of(4));
    }

    #[test]
    fn a_divided_square_is_exact_over_a_day() {
        let day = Time::from_secs(86_400);
        let third = square(16_000_000, Time::ZERO).divided_by(3);
        assert_eq!(third.edges_between(Time::ZERO, day), 2 * 16_000_000 * 86_400 / 3);
        assert_eq!(third.edge_at_or_before(day), Some(day));
        assert_eq!((third.frequency().as_hz(), third.divider()), (16_000_000, 3));
    }

    #[test]
    fn a_square_has_a_frequency_in_hertz_only_if_it_is_a_whole_number() {
        let square = square(16_000_000, Time::ZERO);
        assert_eq!(square.hz(), Some(16_000_000));
        assert_eq!(square.divided_by(4).hz(), Some(4_000_000));
        assert_eq!(square.divided_by(3).hz(), None);
    }

    #[test]
    fn edges_are_counted_after_one_time_and_up_to_another() {
        let square = square(1_000_000, Time::ZERO);
        let ns = Time::from_ns;
        assert_eq!(square.edges_between(ns(0), ns(499)), 0);
        assert_eq!(square.edges_between(ns(0), ns(500)), 1);
        assert_eq!(square.edges_between(ns(500), ns(1_000)), 1);
        assert_eq!(square.edges_between(ns(500), ns(400)), 0);
    }

    #[test]
    fn the_edges_both_ways_are_each_edge() {
        let clock = square(3_333_333, Time::from_ps(12_345));
        let wave = Wave::Clock { clock, high: Level::High, low: Level::Low };
        let edges = wave.edges().unwrap();
        for n in 1..50 {
            let edge = clock.time_of(n - 1).unwrap();
            assert_eq!(edges.nth_after(Time::ZERO, n as u64), Some(edge));
            assert_eq!(edges.between(Time::ZERO, edge), n as u64);
            assert_eq!(edges.between(Time::ZERO, edge - Time::from_ps(1)), n as u64 - 1);
        }
        assert_eq!(Wave::Clock { clock, high: Level::High, low: Level::Unknown }.edges(), None);
        assert_eq!(Wave::Steady(Level::High).edges(), None);
    }

    #[test]
    fn the_edges_one_way_are_every_other_edge() {
        use Level::{High, Low};
        let clock = square(3_333_333, Time::from_ps(12_345));
        for (high, low) in [(High, Low), (Low, High)] {
            let wave = Wave::Clock { clock, high, low };
            for level in [High, Low] {
                let edges = wave.edges_to(level).unwrap();
                assert_eq!(edges == clock.rises(), level == high);
                let mut time = Time::ZERO;
                for n in 1..50 {
                    let edge = edges.nth_after(Time::ZERO, n).unwrap();
                    // The clock is low before its first edge, which is not one
                    // to the level that it then has.
                    assert_eq!(
                        (wave.at(edge - Time::from_ps(1)) == level, wave.at(edge)),
                        (false, level)
                    );
                    assert_eq!(edges.nth_after(time, 1), Some(edge));
                    assert_eq!(edges.between(time, edge), 1);
                    assert_eq!(edges.between(time, edge - Time::from_ps(1)), 0);
                    assert_eq!(edges.between(Time::ZERO, edge), n);
                    time = edge;
                }
            }
        }
    }

    #[test]
    fn only_a_clock_between_high_and_low_has_edges_one_way() {
        let clock = square(1_000_000, Time::ZERO);
        let unclear = Wave::Clock { clock, high: Level::High, low: Level::Unknown };
        assert_eq!(unclear.edges_to(Level::High), None);
        assert_eq!(Wave::Steady(Level::High).edges_to(Level::High), None);
        let clear = Wave::Clock { clock, high: Level::High, low: Level::Low };
        assert_eq!(clear.edges_to(Level::Floating), None);
        let late = clear.edges_to(Level::High).unwrap();
        assert_eq!(late.nth_after(Time::ZERO, u64::MAX / 4), None);
    }

    #[test]
    fn half_a_period_is_the_shortest_time_between_two_edges() {
        let square = square(3_333_333, Time::ZERO).divided_by(3);
        let edges = (0..100).map(|edge| square.time_of(edge).unwrap());
        let gaps = edges.clone().skip(1).zip(edges).map(|(to, from)| to - from);
        assert_eq!(gaps.min(), Some(square.half_period()));
    }

    #[test]
    fn a_square_is_low_before_its_first_rising_edge() {
        let ns = Time::from_ns;
        let square = square(1_000_000, ns(300));
        assert_eq!(square.half_at(ns(0)), Half::Low);
        assert_eq!(square.half_at(ns(300) - Time::from_ps(1)), Half::Low);
        assert_eq!(square.half_at(ns(300)), Half::High);
        assert_eq!(square.edge_at_or_before(ns(299)), None);
        assert_eq!(square.edge_after(ns(0)), Some(ns(300)));
        assert_eq!(square.edges_between(ns(0), ns(299)), 0);
        assert_eq!(square.edges_between(ns(0), ns(800)), 2);
    }

    #[test]
    #[should_panic(expected = "a clock of 0 Hz")]
    fn a_square_without_a_frequency_is_refused() {
        square(0, Time::ZERO);
    }

    #[test]
    #[should_panic(expected = "a clock's divider is out of range")]
    fn a_square_divided_by_zero_is_refused() {
        let _ = square(1_000, Time::ZERO).divided_by(0);
    }
}
