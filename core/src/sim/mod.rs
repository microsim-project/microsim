//! Simulation time: the global timeline, clocks and the event queue.
//!
//! Nothing in here knows about any particular CPU or chip.

use std::fmt;
use std::ops::{Add, AddAssign, Sub};

mod loan;
pub mod net;
pub mod root;
mod scheduler;
pub mod task;

pub use loan::{Loan, LoanMut, Taken};
pub use root::{Activity, Device, DeviceCx, DeviceId, Effect, Id, Pollable, Sim, Stop};
pub use scheduler::{EventId, Scheduler};
pub use task::{Signal, State, Task, TaskCx, TaskId, first, join};

const PS_PER_SECOND: u128 = 1_000_000_000_000;

/// A point on the global timeline, or a span of it, in picoseconds.
///
/// A `u64` of picoseconds covers about 213 days.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Time(u64);

impl Time {
    pub const ZERO: Time = Time(0);
    pub const MAX: Time = Time(u64::MAX);

    pub const fn from_ps(ps: u64) -> Time {
        Time(ps)
    }
    pub const fn from_ns(ns: u64) -> Time {
        Time::checked(ns.checked_mul(1_000))
    }
    pub const fn from_us(us: u64) -> Time {
        Time::checked(us.checked_mul(1_000_000))
    }
    pub const fn from_ms(ms: u64) -> Time {
        Time::checked(ms.checked_mul(1_000_000_000))
    }
    pub const fn from_secs(secs: u64) -> Time {
        Time::checked(secs.checked_mul(1_000_000_000_000))
    }
    pub const fn as_ps(self) -> u64 {
        self.0
    }

    /// Panics on `None`. Time past [`Time::MAX`], or before zero, is a bug
    /// in the caller: wrapping around would put an event at the wrong
    /// time without anyone noticing.
    const fn checked(ps: Option<u64>) -> Time {
        match ps {
            Some(ps) => Time(ps),
            None => panic!("simulation time overflowed"),
        }
    }
}

impl Add for Time {
    type Output = Time;
    fn add(self, rhs: Time) -> Time {
        Time::checked(self.0.checked_add(rhs.0))
    }
}

impl AddAssign for Time {
    fn add_assign(&mut self, rhs: Time) {
        *self = *self + rhs;
    }
}

impl Sub for Time {
    type Output = Time;
    fn sub(self, rhs: Time) -> Time {
        Time::checked(self.0.checked_sub(rhs.0))
    }
}

impl fmt::Display for Time {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let ps = self.0;
        write!(f, "{}.{:012} s", ps / 1_000_000_000_000, ps % 1_000_000_000_000)
    }
}

/// A clock: a numbered sequence of edges on the timeline.
///
/// Things that wait "n clock cycles" count edges of a clock rather than
/// multiplying by a period, so the answer stays right when the frequency
/// changes. Edge times are computed from the edge number, not accumulated,
/// so a frequency whose period is not a whole number of picoseconds does not
/// drift.
///
/// A clock remembers every frequency it has had: the time of a past edge
/// does not change when the frequency does.
#[derive(Clone, Debug)]
pub struct Clock {
    /// Never empty; later segments start at later edges.
    segments: Vec<Segment>,
}

/// A stretch of edges at one frequency.
#[derive(Clone, Copy, Debug)]
struct Segment {
    hz: u64,
    /// The edge and time at which this frequency took effect.
    base_edge: u64,
    base_time: Time,
}

impl Segment {
    fn time_of_edge(&self, edge: u64) -> Time {
        let since = u128::from(edge - self.base_edge);
        let ps = u64::try_from(since * PS_PER_SECOND / u128::from(self.hz)).ok();
        Time(
            ps.and_then(|ps| self.base_time.0.checked_add(ps)).expect("simulation time overflowed"),
        )
    }
}

impl Clock {
    /// A clock whose edge 0 is at time zero.
    pub fn new(hz: u64) -> Clock {
        Self::check(hz);
        Clock { segments: vec![Segment { hz, base_edge: 0, base_time: Time::ZERO }] }
    }

    fn check(hz: u64) {
        assert!(hz > 0 && u128::from(hz) <= PS_PER_SECOND, "clock frequency out of range");
    }

    /// The current frequency: that of the latest change.
    pub fn hz(&self) -> u64 {
        self.segments[self.segments.len() - 1].hz
    }

    /// How often the frequency has changed. Lets a copy of a clock tell
    /// whether it is out of date.
    pub fn changes(&self) -> usize {
        self.segments.len() - 1
    }

    /// Time of the given edge.
    pub fn time_of_edge(&self, edge: u64) -> Time {
        let segment = self.segments.iter().rev().find(|segment| segment.base_edge <= edge);
        segment.expect("the first segment starts at edge 0").time_of_edge(edge)
    }

    /// The first edge at or after the given time.
    pub fn edge_at_or_after(&self, time: Time) -> u64 {
        let segment = self.segments.iter().rev().find(|segment| segment.base_time <= time);
        let segment = segment.expect("the first segment starts at time zero");
        let ps = u128::from(time.0 - segment.base_time.0);
        let edges = (ps * u128::from(segment.hz)).div_ceil(PS_PER_SECOND);
        segment.base_edge.saturating_add(u64::try_from(edges).unwrap_or(u64::MAX))
    }

    /// Change the frequency from the given edge onwards. Edges before it
    /// keep their times.
    pub fn set_frequency(&mut self, from_edge: u64, hz: u64) {
        Self::check(hz);
        let last = self.segments[self.segments.len() - 1];
        assert!(from_edge >= last.base_edge, "a clock's past cannot be changed");
        let segment = Segment { hz, base_edge: from_edge, base_time: last.time_of_edge(from_edge) };
        if from_edge == last.base_edge {
            self.segments.pop();
        }
        self.segments.push(segment);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn edges_of_a_16_mhz_clock_are_62500_ps_apart() {
        let clock = Clock::new(16_000_000);
        assert_eq!(clock.time_of_edge(0), Time::ZERO);
        assert_eq!(clock.time_of_edge(1), Time::from_ps(62_500));
        assert_eq!(clock.time_of_edge(16_000_000), Time::from_secs(1));
    }

    #[test]
    fn a_period_that_is_not_a_whole_picosecond_does_not_drift() {
        // 11.0592 MHz, the classic UART crystal: the period is 90422.45... ps.
        let clock = Clock::new(11_059_200);
        assert_eq!(clock.time_of_edge(1), Time::from_ps(90_422));
        assert_eq!(clock.time_of_edge(11_059_200), Time::from_secs(1));
        assert_eq!(clock.time_of_edge(11_059_200 * 3600), Time::from_secs(3600));
    }

    #[test]
    fn edge_lookup_inverts_edge_time() {
        for hz in [1, 32_768, 1_000_000, 11_059_200, 16_000_000, 20_000_000] {
            let clock = Clock::new(hz);
            for edge in [0, 1, 2, 3, 1000, 12_345_678] {
                let time = clock.time_of_edge(edge);
                assert_eq!(clock.edge_at_or_after(time), edge, "{hz} Hz, edge {edge}");
                assert_eq!(clock.edge_at_or_after(time + Time::from_ps(1)), edge + 1);
            }
        }
    }

    #[test]
    fn frequency_changes_keep_edge_numbers_and_past_times() {
        let mut clock = Clock::new(16_000_000);
        clock.set_frequency(1000, 1_000_000);
        assert_eq!(clock.time_of_edge(1000), Time::from_ps(62_500_000));
        assert_eq!(clock.time_of_edge(1001), Time::from_ps(63_500_000));
        assert_eq!(clock.edge_at_or_after(Time::from_ps(63_000_000)), 1001);
    }

    #[test]
    fn edges_before_a_frequency_change_keep_their_times() {
        let mut clock = Clock::new(16_000_000);
        clock.set_frequency(1000, 1_000_000);
        clock.set_frequency(1010, 2_000_000);
        assert_eq!(clock.hz(), 2_000_000);
        assert_eq!(clock.changes(), 2);
        assert_eq!(clock.time_of_edge(999), Time::from_ps(62_437_500));
        assert_eq!(clock.time_of_edge(1009), Time::from_ps(71_500_000));
        assert_eq!(clock.time_of_edge(1011), Time::from_ps(73_000_000));
        for edge in [0, 1, 999, 1000, 1001, 1009, 1010, 1011, 5000] {
            let time = clock.time_of_edge(edge);
            assert_eq!(clock.edge_at_or_after(time), edge);
            assert_eq!(clock.edge_at_or_after(time + Time::from_ps(1)), edge + 1);
        }
        // A second change at the same edge replaces the first.
        clock.set_frequency(1010, 4_000_000);
        assert_eq!(clock.changes(), 2);
        assert_eq!(clock.time_of_edge(1011), Time::from_ps(72_750_000));
    }

    // These panic in release builds too, where plain u64 arithmetic would
    // wrap without a word.
    #[test]
    #[should_panic(expected = "simulation time overflowed")]
    fn adding_past_the_end_of_the_timeline_panics() {
        let _ = Time::MAX + Time::from_ps(1);
    }

    #[test]
    #[should_panic(expected = "simulation time overflowed")]
    fn add_assign_past_the_end_of_the_timeline_panics() {
        let mut time = Time::MAX;
        time += Time::from_ps(1);
    }

    #[test]
    #[should_panic(expected = "simulation time overflowed")]
    fn subtracting_below_zero_panics() {
        let _ = Time::from_ps(1) - Time::from_ps(2);
    }

    #[test]
    #[should_panic(expected = "simulation time overflowed")]
    fn a_span_too_long_for_the_timeline_panics() {
        // About 213 days fit; 214 days don't.
        let _ = Time::from_secs(214 * 24 * 60 * 60);
    }

    #[test]
    fn spans_convert_to_picoseconds() {
        assert_eq!(Time::from_ns(3).as_ps(), 3_000);
        assert_eq!(Time::from_us(3).as_ps(), 3_000_000);
        assert_eq!(Time::from_ms(3).as_ps(), 3_000_000_000);
        assert_eq!(Time::from_secs(3).as_ps(), 3_000_000_000_000);
        assert_eq!(Time::from_secs(5) - Time::from_secs(2), Time::from_secs(3));
    }

    #[test]
    #[should_panic(expected = "simulation time overflowed")]
    fn running_past_the_end_of_the_timeline_is_an_error_not_a_wraparound() {
        Clock::new(1).time_of_edge(20_000_000);
    }
}
