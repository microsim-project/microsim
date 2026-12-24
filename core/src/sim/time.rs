//! Simulation time: the global timeline, and the clocks that turn cycles
//! into times.

use std::fmt;
use std::ops::{Add, AddAssign, Mul, Sub};
use std::str::FromStr;

const PS_PER_SECOND: u128 = 1_000_000_000_000;

/// A point on the global timeline, or a span of it, in picoseconds.
///
/// A `u64` of picoseconds covers about 213 days. Arithmetic that leaves
/// that range panics.
///
/// A time shows in the unit that suits it, exactly, or rounded to a
/// precision. It parses from a number and a unit, as it shows:
///
/// ```
/// # use microsim_core::sim::Time;
/// let time = Time::from_ns(172_375);
/// assert_eq!(time.to_string(), "172.375 µs");
/// assert_eq!(format!("{time:.1}"), "172.4 µs");
/// assert_eq!("172.375us".parse(), Ok(time));
/// assert_eq!(Time::from_ms(1) * 3, Time::from_ms(3));
/// ```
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

impl Mul<u64> for Time {
    type Output = Time;
    fn mul(self, rhs: u64) -> Time {
        Time::checked(self.0.checked_mul(rhs))
    }
}

/// The units a time shows and parses in, with the picoseconds in each and
/// the decimal places of a picosecond.
const UNITS: [(&str, u64, usize); 5] = [
    ("ps", 1, 0),
    ("ns", 1_000, 3),
    ("µs", 1_000_000, 6),
    ("ms", 1_000_000_000, 9),
    ("s", 1_000_000_000_000, 12),
];

/// In the largest unit of which it is at least one, or in seconds if it is
/// zero. Without a precision it is exact, with no trailing zeros. With one
/// it is rounded to that many decimal places, halves up.
impl fmt::Display for Time {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let ps = self.0;
        let (unit, per_unit, places) = match ps {
            0 => UNITS[4],
            _ => *UNITS.iter().rev().find(|&&(_, per_unit, _)| ps >= per_unit).unwrap(),
        };
        let (whole, fraction) = match f.precision() {
            None => {
                let fraction = format!("{:0places$}", ps % per_unit);
                (ps / per_unit, fraction.trim_end_matches('0').to_owned())
            }
            Some(precision) if precision >= places => {
                let digits = match places {
                    0 => String::new(),
                    _ => format!("{:0places$}", ps % per_unit),
                };
                (ps / per_unit, digits + &"0".repeat(precision - places))
            }
            Some(precision) => {
                // In steps of the last place shown, halves rounded up.
                let step = 10u128.pow((places - precision) as u32);
                let steps = (u128::from(ps) + step / 2) / step;
                let per_unit = 10u128.pow(precision as u32);
                let whole = u64::try_from(steps / per_unit).expect("no larger than the time");
                let fraction = match precision {
                    0 => String::new(),
                    _ => format!("{:0precision$}", steps % per_unit),
                };
                (whole, fraction)
            }
        };
        match fraction.is_empty() {
            true => write!(f, "{whole} {unit}"),
            false => write!(f, "{whole}.{fraction} {unit}"),
        }
    }
}

/// Why text is not a time.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ParseTimeError {
    /// It does not start with a number.
    NoNumber(String),
    /// It has a number and no unit.
    NoUnit(String),
    /// Its unit is not one of ps, ns, us or µs, ms and s.
    Unit(String),
    /// It has a part of a picosecond.
    TooFine(String),
    /// It is longer than [`Time::MAX`].
    TooLong(String),
}

impl fmt::Display for ParseTimeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ParseTimeError::NoNumber(text) => {
                write!(f, "{text:?} is not a time such as 500ms: it needs a number first")
            }
            ParseTimeError::NoUnit(text) => write!(f, "{text:?} needs a unit: ps, ns, us, ms or s"),
            ParseTimeError::Unit(unit) => {
                write!(f, "{unit:?} is not a unit of time: use ps, ns, us, ms or s")
            }
            ParseTimeError::TooFine(text) => write!(f, "{text:?} has a part of a picosecond"),
            ParseTimeError::TooLong(text) => write!(f, "{text:?} is too long"),
        }
    }
}

impl std::error::Error for ParseTimeError {}

/// A number and a unit, such as `500ms`, `1.5 us` or `2 µs`: ps, ns, us or
/// µs, ms, or s. A space between them is allowed.
impl FromStr for Time {
    type Err = ParseTimeError;

    fn from_str(text: &str) -> Result<Time, ParseTimeError> {
        let end = text.find(|c: char| !c.is_ascii_digit() && c != '.').unwrap_or(text.len());
        let (number, unit) = text.split_at(end);
        let (whole, fraction) = number.split_once('.').unwrap_or((number, ""));
        if whole.is_empty() || fraction.contains('.') {
            return Err(ParseTimeError::NoNumber(text.into()));
        }
        let unit = unit.strip_prefix(' ').unwrap_or(unit);
        let unit = if unit == "us" { "µs" } else { unit };
        let &(_, per_unit, places) = match unit {
            "" => return Err(ParseTimeError::NoUnit(text.into())),
            _ => UNITS
                .iter()
                .find(|&&(name, ..)| name == unit)
                .ok_or_else(|| ParseTimeError::Unit(unit.into()))?,
        };
        let fraction = fraction.trim_end_matches('0');
        if fraction.len() > places {
            return Err(ParseTimeError::TooFine(text.into()));
        }
        let too_long = || ParseTimeError::TooLong(text.into());
        let whole: u64 = whole.parse().map_err(|_| too_long())?;
        let fraction: u64 = match fraction {
            "" => 0,
            digits => {
                digits.parse::<u64>().expect("digits") * 10u64.pow((places - digits.len()) as u32)
            }
        };
        whole
            .checked_mul(per_unit)
            .and_then(|ps| ps.checked_add(fraction))
            .map(Time)
            .ok_or_else(too_long)
    }
}

/// How fast a clock runs, and how fast it is meant to.
///
/// The two differ for an RC oscillator, whose frequency is off its nominal one
/// within the limits of its datasheet, and for the clocks that come from it.
/// Time passes at the actual frequency. A limit in a datasheet, such as the
/// fastest clock a flash keeps up with, is for the nominal one: a chip may run
/// at 16 MHz from its RC oscillator of 16 MHz, whichever side of that it is on.
///
/// A number of hertz is a rate that is exact.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rate {
    /// The actual frequency.
    pub hz: u64,
    /// The nominal frequency.
    pub nominal_hz: u64,
}

impl Rate {
    /// The rate of a clock of nominally `nominal_hz` that comes from this one,
    /// divided or multiplied: it is off by the same factor, to the hertz.
    pub fn derived(self, nominal_hz: u64) -> Rate {
        let (hz, nominal) = (u128::from(self.hz), u128::from(self.nominal_hz));
        let actual = (u128::from(nominal_hz) * hz + nominal / 2) / nominal;
        Rate { hz: u64::try_from(actual).expect("a clock's frequency"), nominal_hz }
    }
}

impl From<u64> for Rate {
    /// A clock that runs at exactly its nominal frequency.
    fn from(hz: u64) -> Rate {
        Rate { hz, nominal_hz: hz }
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
///
/// A clock can stop, as one behind a gate does, and start again in step
/// with another clock. While it is stopped its next edge has no time yet.
/// Edge numbers carry on from where it stopped.
#[derive(Clone, Debug)]
pub struct Clock {
    /// Never empty; later segments start at later edges.
    segments: Vec<Segment>,
    /// The last edge before the clock stopped, while it is stopped.
    stopped: Option<u64>,
    /// How often the clock has changed its frequency, stopped or started.
    changes: usize,
}

/// A change of a clock's frequency, from an edge on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ClockChange {
    pub from_edge: u64,
    pub rate: Rate,
    /// The phase of the clock switched to, if it has its own: its edges
    /// fall at this time and whole periods from it, and edge `from_edge` at
    /// the first of them at or after the time it had, as a glitch-free
    /// switch to a running oscillator stretches the last cycle of the old
    /// clock. Without one, edge `from_edge` keeps its time.
    pub phase: Option<Time>,
    /// The time that edge `from_edge` comes at, or with `phase` at the first
    /// of the clock's edges at or after, in place of the time it had: a
    /// switch that holds the old clock until an edge of the new one, as a
    /// synchronised switch does, puts it at that edge.
    pub at: Option<Time>,
}

/// A stretch of edges at one frequency.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Segment {
    hz: u64,
    nominal_hz: u64,
    /// The edge and time at which this frequency took effect.
    base_edge: u64,
    base_time: Time,
    /// The time from which the segment's periods count, and the periods
    /// from it to the base edge: edge `base_edge + n` falls at `phase`
    /// plus `periods + n` periods.
    phase: Time,
    periods: u64,
    /// The time the base edge would have had without the segment, which a
    /// phase moves it from.
    due: Time,
    /// Whether the clock was stopped before the base edge.
    restarted: bool,
}

impl Segment {
    /// A segment from `edge` at `time`, whose periods count from there.
    fn new(rate: Rate, edge: u64, time: Time) -> Segment {
        let Rate { hz, nominal_hz } = rate;
        Segment {
            hz,
            nominal_hz,
            base_edge: edge,
            base_time: time,
            phase: time,
            periods: 0,
            due: time,
            restarted: false,
        }
    }

    fn time_of_edge(&self, edge: u64) -> Time {
        Segment::time_of_period(self.phase, self.hz, self.periods + (edge - self.base_edge))
    }

    /// The time of period `periods` of a clock of `hz` from `phase`.
    fn time_of_period(phase: Time, hz: u64, periods: u64) -> Time {
        let ps = u64::try_from(u128::from(periods) * PS_PER_SECOND / u128::from(hz)).ok();
        Time(ps.and_then(|ps| phase.0.checked_add(ps)).expect("simulation time overflowed"))
    }

    /// The first period at or after `time`, of a clock of `hz` from
    /// `phase`, which `time` is not before.
    fn period_at_or_after(phase: Time, hz: u64, time: Time) -> u64 {
        let ps = u128::from(time.0 - phase.0);
        u64::try_from((ps * u128::from(hz)).div_ceil(PS_PER_SECOND)).unwrap_or(u64::MAX)
    }
}

impl Clock {
    /// A clock whose edge 0 is at time zero.
    pub fn new(rate: impl Into<Rate>) -> Clock {
        Clock::starting(rate, Time::ZERO)
    }

    /// A clock whose edge 0 is at `time`, such as that of a chip added to
    /// a simulation that has already run.
    pub fn starting(rate: impl Into<Rate>, time: Time) -> Clock {
        let rate = rate.into();
        Self::check(rate.hz);
        Clock { segments: vec![Segment::new(rate, 0, time)], stopped: None, changes: 0 }
    }

    fn check(hz: u64) {
        assert!(hz > 0 && u128::from(hz) <= PS_PER_SECOND, "clock frequency out of range");
    }

    /// The current frequency: that of the latest change. A stopped clock
    /// has the frequency it ran at.
    pub fn hz(&self) -> u64 {
        self.segments[self.segments.len() - 1].hz
    }

    /// The frequency that the clock is meant to have now, which limits in a
    /// datasheet are for: see [`Rate`].
    pub fn nominal_hz(&self) -> u64 {
        self.segments[self.segments.len() - 1].nominal_hz
    }

    /// The clock's current rate.
    pub fn rate(&self) -> Rate {
        Rate { hz: self.hz(), nominal_hz: self.nominal_hz() }
    }

    /// How often the clock has changed its frequency, stopped or started.
    ///
    /// Lets a copy of a clock tell whether it is out of date. Each change
    /// counts, also one from the same edge as the last, unless it leaves the
    /// clock as it is.
    pub fn changes(&self) -> usize {
        self.changes
    }

    /// The last edge before the clock stopped, while it is stopped.
    pub fn stopped(&self) -> Option<u64> {
        self.stopped
    }

    /// Time of the given edge. Panics for an edge after a stopped clock's
    /// last, which has no time yet.
    pub fn time_of_edge(&self, edge: u64) -> Time {
        if let Some(last) = self.stopped {
            assert!(edge <= last, "edge {edge} of a clock stopped after edge {last} has no time");
        }
        let segment = self.segments.iter().rev().find(|segment| segment.base_edge <= edge);
        segment.expect("the first segment starts at edge 0").time_of_edge(edge)
    }

    /// A time that no cycle which ends after edge `from` and up to edge `to` is
    /// longer than. It is the longest of them, to the picosecond, unless the
    /// frequency changes at `from` or `to`.
    pub fn longest_cycle(&self, from: u64, to: u64) -> Time {
        let mut longest = Time::ZERO;
        let mut end = u64::MAX;
        for segment in self.segments.iter().rev() {
            let base = segment.base_edge;
            if base <= to && end > from {
                // A period, as its edges are rounded.
                longest = longest.max(Time(PS_PER_SECOND.div_ceil(u128::from(segment.hz)) as u64));
                if base > from {
                    longest = longest.max(segment.base_time - self.time_of_edge(base - 1));
                }
            }
            end = base;
        }
        longest
    }

    /// When the cycle that ends with the given edge started: with the edge
    /// before, or a period before this one if the clock was stopped between
    /// them. The cycle that would end with edge 0 starts with it too.
    pub fn cycle_start(&self, edge: u64) -> Time {
        let before = self.time_of_edge(edge.saturating_sub(1));
        match self.segments.iter().rev().find(|segment| segment.base_edge <= edge) {
            Some(segment) if segment.restarted && segment.base_edge == edge => {
                let period = Segment::time_of_period(Time::ZERO, segment.hz, 1);
                before.max(Time(segment.base_time.0.saturating_sub(period.0)))
            }
            _ => before,
        }
    }

    /// The first edge at or after the given time: edge 0 for a time
    /// before the clock starts. For a time while the clock was stopped, or
    /// after it stopped, that is the edge it starts again with.
    pub fn edge_at_or_after(&self, time: Time) -> u64 {
        let found = self.segments.iter().rposition(|segment| segment.base_time <= time);
        let Some(index) = found else { return 0 };
        let segment = &self.segments[index];
        // The edges of a segment end where the next begins, which is later
        // than they would reach if the clock stopped between them.
        let end = match self.segments.get(index + 1) {
            Some(next) => next.base_edge,
            None => self.stopped.map_or(u64::MAX, |last| last + 1),
        };
        let period = Segment::period_at_or_after(segment.phase, segment.hz, time);
        segment.base_edge.saturating_add(period - segment.periods).min(end)
    }

    /// Stop the clock after edge `last`: it has no edges after that until
    /// [`Clock::follow`] starts it again. Edges up to `last` keep their
    /// times.
    ///
    /// `last` may be the edge before the latest change, which then never
    /// happens, as when a gate closes again before the edge it opened for.
    pub fn stop(&mut self, last: u64) {
        assert!(self.stopped.is_none(), "a stopped clock cannot stop again");
        let base = self.segments[self.segments.len() - 1].base_edge;
        if last + 1 == base && self.segments.len() > 1 {
            self.segments.pop();
        } else {
            assert!(last >= base, "a clock's past cannot be changed");
        }
        self.stopped = Some(last);
        self.changes += 1;
    }

    /// From edge `from_edge` on, have the edges fall on those of `other`
    /// from its edge `other_edge`, at its frequency: edge `from_edge + n` is
    /// at the time of `other`'s edge `other_edge + n`, to the picosecond.
    /// That starts a stopped clock again, with `from_edge` the edge after
    /// its last, or keeps a gated clock in step with the clock it gates
    /// when that one changes.
    ///
    /// Only until `other` next changes: following a change of it takes a
    /// call of its own.
    pub fn follow(&mut self, from_edge: u64, other: &Clock, other_edge: u64) {
        assert!(other.stopped.is_none_or(|last| other_edge <= last), "a stopped clock leads none");
        let last = self.segments[self.segments.len() - 1];
        assert!(from_edge >= last.base_edge, "a clock's past cannot be changed");
        if let Some(stopped) = self.stopped {
            assert_eq!(from_edge, stopped + 1, "a clock starts again with the edge after its last");
        }
        let lead = other.segments.iter().rev().find(|segment| segment.base_edge <= other_edge);
        let lead = lead.expect("the first segment starts at edge 0");
        let segment = Segment {
            hz: lead.hz,
            nominal_hz: lead.nominal_hz,
            base_edge: from_edge,
            base_time: lead.time_of_edge(other_edge),
            phase: lead.phase,
            periods: lead.periods + (other_edge - lead.base_edge),
            due: lead.time_of_edge(other_edge),
            restarted: self.stopped.is_some() || last.restarted && from_edge == last.base_edge,
        };
        if from_edge > 0 {
            let before = self.time_of_edge(from_edge - 1);
            assert!(segment.base_time > before, "a clock's edges come one after another");
        }
        self.stopped = None;
        if segment != last {
            self.begin(segment);
        }
    }

    /// Change the frequency from the given edge onwards. Edges before it
    /// keep their times.
    pub fn set_frequency(&mut self, from_edge: u64, rate: impl Into<Rate>) {
        self.change(ClockChange { from_edge, rate: rate.into(), phase: None, at: None });
    }

    /// Change the frequency as `change` says. Edges before its edge keep
    /// their times. It replaces a change from the same edge, or from the edge
    /// after, as if that had not been made.
    pub fn change(&mut self, change: ClockChange) {
        self.change_at(Time::ZERO, change);
    }

    /// [`Clock::change`], made at `now`: the edge that it is from may be the
    /// one that a change with a phase moved, and does not come before `now`.
    pub(crate) fn change_at(&mut self, now: Time, change: ClockChange) {
        let ClockChange { from_edge, rate, phase, at } = change;
        let Rate { hz, nominal_hz } = rate;
        Self::check(hz);
        assert!(self.stopped.is_none(), "a stopped clock has no frequency to change");
        // The change from the edge after never happens.
        let base = self.segments[self.segments.len() - 1].base_edge;
        let dropped = self.segments.len() > 1 && base == from_edge + 1;
        if dropped {
            self.segments.pop();
        }
        let last = self.segments[self.segments.len() - 1];
        assert!(from_edge >= last.base_edge, "a clock's past cannot be changed");
        let replaces = from_edge == last.base_edge;
        let due = if replaces { last.due } else { last.time_of_edge(from_edge) };
        let time = at.unwrap_or(due).max(now);
        let restarted = last.restarted && replaces;
        let segment = match phase {
            None => Segment { due, restarted, ..Segment::new(rate, from_edge, time) },
            Some(phase) => {
                let periods =
                    if time < phase { 0 } else { Segment::period_at_or_after(phase, hz, time) };
                let base_time = Segment::time_of_period(phase, hz, periods);
                Segment {
                    hz,
                    nominal_hz,
                    base_edge: from_edge,
                    base_time,
                    phase,
                    periods,
                    due,
                    restarted,
                }
            }
        };
        if segment != last {
            self.begin(segment);
        } else if dropped {
            self.changes += 1;
        }
    }

    /// Whether the clock's last change is from an edge after `edge`.
    pub(crate) fn changes_after(&self, edge: u64) -> bool {
        self.segments[self.segments.len() - 1].base_edge > edge
    }

    /// Go on with `segment`, which replaces the last one if it is from the same
    /// edge.
    fn begin(&mut self, segment: Segment) {
        if self.segments[self.segments.len() - 1].base_edge == segment.base_edge {
            self.segments.pop();
        }
        self.segments.push(segment);
        self.changes += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[should_panic(expected = "clock frequency out of range")]
    fn a_clock_of_zero_hz_is_refused() {
        let _ = Clock::new(0);
    }

    /// Time counts in picoseconds, so a clock has at most one edge in each.
    #[test]
    #[should_panic(expected = "clock frequency out of range")]
    fn a_clock_faster_than_an_edge_a_picosecond_is_refused() {
        let _ = Clock::new(1_000_000_000_001);
    }

    #[test]
    fn a_time_shows_exactly_in_the_largest_unit_it_has_one_of() {
        assert_eq!(Time::ZERO.to_string(), "0 s");
        assert_eq!(Time::from_ps(7).to_string(), "7 ps");
        assert_eq!(Time::from_ps(62_500).to_string(), "62.5 ns");
        assert_eq!(Time::from_ns(172_375).to_string(), "172.375 µs");
        assert_eq!(Time::from_us(2).to_string(), "2 µs");
        assert_eq!(Time::from_ms(61_250).to_string(), "61.25 s");
        assert_eq!(Time::from_ps(1_000_000_000_001).to_string(), "1.000000000001 s");
    }

    #[test]
    fn a_time_with_a_precision_is_rounded_to_it() {
        assert_eq!(format!("{:.1}", Time::from_ns(172_375)), "172.4 µs");
        assert_eq!(format!("{:.1}", Time::from_ns(172_349)), "172.3 µs");
        assert_eq!(format!("{:.1}", Time::from_ns(172_350)), "172.4 µs");
        assert_eq!(format!("{:.0}", Time::from_ns(172_500)), "173 µs");
        assert_eq!(format!("{:.1}", Time::from_ms(20)), "20.0 ms");
        assert_eq!(format!("{:.3}", Time::from_secs(2)), "2.000 s");
        assert_eq!(format!("{:.4}", Time::from_ns(1)), "1.0000 ns");
        assert_eq!(format!("{:.1}", Time::from_ps(7)), "7.0 ps");
        assert_eq!(format!("{:.1}", Time::MAX), "18446744.1 s");
    }

    #[test]
    fn a_time_parses_from_a_number_and_a_unit() {
        let parse = |text: &str| text.parse::<Time>();
        assert_eq!(parse("250us"), Ok(Time::from_us(250)));
        assert_eq!(parse("250µs"), Ok(Time::from_us(250)));
        assert_eq!(parse("2s"), Ok(Time::from_secs(2)));
        assert_eq!(parse("7ps"), Ok(Time::from_ps(7)));
        assert_eq!(parse("1.5ms"), Ok(Time::from_us(1_500)));
        assert_eq!(parse("10 ms"), Ok(Time::from_ms(10)));
        assert_eq!(parse("62.500ns"), Ok(Time::from_ps(62_500)));
    }

    #[test]
    fn a_time_parses_back_from_how_it_shows() {
        for time in [Time::ZERO, Time::from_ps(7), Time::from_ns(172_375), Time::from_ms(61_250)] {
            assert_eq!(time.to_string().parse(), Ok(time));
        }
    }

    #[test]
    fn text_that_is_not_a_time_says_what_is_wrong() {
        let error = |text: &str| text.parse::<Time>().unwrap_err().to_string();
        assert_eq!(error("ms"), r#""ms" is not a time such as 500ms: it needs a number first"#);
        assert_eq!(error(".5ms"), r#"".5ms" is not a time such as 500ms: it needs a number first"#);
        assert_eq!(
            error("1.2.3ms"),
            r#""1.2.3ms" is not a time such as 500ms: it needs a number first"#
        );
        assert_eq!(error("10"), r#""10" needs a unit: ps, ns, us, ms or s"#);
        assert_eq!(error("10 min"), r#""min" is not a unit of time: use ps, ns, us, ms or s"#);
        assert_eq!(error("1.5ps"), r#""1.5ps" has a part of a picosecond"#);
        assert_eq!(error("99999999s"), r#""99999999s" is too long"#);
        assert_eq!(error("99999999999999999999ps"), r#""99999999999999999999ps" is too long"#);
    }

    #[test]
    fn a_time_multiplies_by_a_count() {
        assert_eq!(Time::from_ms(1) * 2, Time::from_ms(2));
        assert_eq!(Time::from_ns(62) * 3, Time::from_ns(186));
    }

    #[test]
    #[should_panic(expected = "simulation time overflowed")]
    fn a_product_past_the_longest_time_panics() {
        let _ = Time::MAX * 2;
    }

    #[test]
    fn a_clock_that_starts_later_counts_its_edges_from_then() {
        let clock = Clock::starting(16_000_000, Time::from_us(3));
        assert_eq!(clock.time_of_edge(0), Time::from_us(3));
        assert_eq!(clock.time_of_edge(2), Time::from_ps(3_125_000));
        assert_eq!(clock.edge_at_or_after(Time::from_ps(3_062_500)), 1);
        assert_eq!(clock.edge_at_or_after(Time::ZERO), 0, "before it starts");
    }

    #[test]
    fn edges_of_a_16_mhz_clock_are_62500_ps_apart() {
        let clock = Clock::new(16_000_000);
        assert_eq!(clock.time_of_edge(0), Time::ZERO);
        assert_eq!(clock.time_of_edge(1), Time::from_ps(62_500));
        assert_eq!(clock.time_of_edge(16_000_000), Time::from_secs(1));
    }

    #[test]
    fn a_clock_of_an_rc_oscillator_runs_at_its_actual_frequency() {
        let rc = Rate { hz: 16_160_000, nominal_hz: 16_000_000 };
        let mut clock = Clock::new(rc);
        assert_eq!(clock.time_of_edge(16_160_000), Time::from_secs(1));
        assert_eq!((clock.hz(), clock.nominal_hz()), (16_160_000, 16_000_000));
        clock.set_frequency(16_160_000, 8_000_000);
        assert_eq!((clock.hz(), clock.nominal_hz()), (8_000_000, 8_000_000), "a crystal's");
        clock.set_frequency(16_160_000, rc.derived(2_000_000));
        assert_eq!(clock.rate(), Rate { hz: 2_020_000, nominal_hz: 2_000_000 });
    }

    #[test]
    fn a_derived_rate_is_rounded_to_the_nearest_hertz() {
        let rc = Rate { hz: 16_000_005, nominal_hz: 16_000_000 };
        assert_eq!(rc.derived(8_000_000).hz, 8_000_003);
        assert_eq!(rc.derived(4_000_000).hz, 4_000_001);
        assert_eq!(rc.derived(64_000_000).hz, 64_000_020);
        assert_eq!(Rate::from(3).derived(1), Rate::from(1));
    }

    /// A clock that follows one of an RC oscillator has its nominal frequency
    /// too.
    #[test]
    fn a_clock_that_follows_another_takes_its_rate() {
        let lead = Clock::new(Rate { hz: 1_010_000, nominal_hz: 1_000_000 });
        let mut clock = Clock::new(1_010_000);
        clock.stop(0);
        clock.follow(1, &lead, 5);
        assert_eq!(clock.rate(), lead.rate());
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
        assert_eq!(clock.time_of_edge(1011), Time::from_ps(72_750_000));
    }

    /// Two changes from one edge count as two, though the second replaces the
    /// first, so that who saw the clock between them can tell.
    #[test]
    fn a_second_change_from_the_same_edge_counts_too() {
        let mut clock = Clock::new(1_000_000);
        clock.set_frequency(5, 2_000_000);
        assert_eq!(clock.changes(), 1);
        clock.set_frequency(5, 4_000_000);
        assert_eq!(clock.changes(), 2);
        // So does a change back to what the clock was.
        clock.set_frequency(5, 1_000_000);
        assert_eq!(clock.changes(), 3);

        let mut gated = Clock::new(1_000_000);
        gated.follow(5, &clock, 5);
        clock.set_frequency(5, 2_000_000);
        gated.follow(5, &clock, 5);
        assert_eq!(gated.changes(), 2);
    }

    /// A change that leaves the clock as it is from that edge on moves no edge,
    /// and does not count.
    #[test]
    fn the_same_change_made_again_does_not_count() {
        let change = ClockChange {
            from_edge: 5,
            rate: 120_000.into(),
            phase: Some(Time::from_us(3)),
            at: None,
        };
        let mut clock = Clock::new(1_000_000);
        clock.change(change);
        clock.change(change);
        assert_eq!(clock.changes(), 1);

        let mut gated = Clock::new(1_000_000);
        gated.follow(5, &clock, 5);
        gated.follow(5, &clock, 5);
        assert_eq!(gated.changes(), 1);
    }

    /// A clock that starts and stops again before its first edge has changed
    /// twice, though it is as it was.
    #[test]
    fn a_start_and_a_stop_before_the_first_edge_both_count() {
        let lead = Clock::new(1_000_000);
        let mut gated = Clock::new(1_000_000);
        gated.stop(10);
        assert_eq!(gated.changes(), 1);
        gated.follow(11, &lead, 25);
        assert_eq!(gated.changes(), 2);
        gated.stop(10);
        assert_eq!(gated.changes(), 3);
    }

    /// A switch to a clock with a phase of its own stretches the last
    /// cycle of the old clock to the first edge of the new one, and the
    /// edges after it fall where that clock's do, here those of 120 kHz
    /// from 3 µs, whose period is no whole number of picoseconds.
    #[test]
    fn a_change_with_a_phase_falls_on_the_edges_of_that_clock() {
        let mut clock = Clock::new(2_000_000);
        let phase = Time::from_us(3);
        let edge_of = |k: u64| Segment::time_of_period(phase, 120_000, k);
        clock.change(ClockChange {
            from_edge: 100,
            rate: 120_000.into(),
            phase: Some(phase),
            at: None,
        });
        // Edge 100 was at 50 µs, and the next edge of 120 kHz is its 6th,
        // at 53 µs.
        assert_eq!(clock.time_of_edge(99), Time::from_us(49) + Time::from_ns(500));
        assert_eq!(clock.time_of_edge(100), edge_of(6));
        assert_eq!(clock.time_of_edge(100), Time::from_us(53));
        for n in [1, 2, 7, 1000, 123_457] {
            let time = clock.time_of_edge(100 + n);
            assert_eq!(time, edge_of(6 + n));
            assert_eq!(clock.edge_at_or_after(time), 100 + n);
            assert_eq!(clock.edge_at_or_after(time + Time::from_ps(1)), 101 + n);
        }
        assert_eq!(clock.edge_at_or_after(Time::from_us(50)), 100);
        // A time in the stretched cycle comes before edge 100 too.
        assert_eq!(clock.edge_at_or_after(Time::from_us(51)), 100);
        // A phase still to come puts the edge at it.
        let mut clock = Clock::new(2_000_000);
        clock.change(ClockChange {
            from_edge: 4,
            rate: 120_000.into(),
            phase: Some(Time::from_us(5)),
            at: None,
        });
        assert_eq!(clock.time_of_edge(4), Time::from_us(5));
    }

    /// A change with a time puts its edge at the first of the phase's clock at
    /// or after it, even before the time the edge had: here edge 100, due at
    /// 50 µs at 2 MHz, at 40.3 µs, the edge of 1 MHz from 0.3 µs at or after
    /// 40.1 µs, and the edges after it at whole periods from there.
    #[test]
    fn a_change_with_a_time_puts_its_edge_at_that_time() {
        let mut clock = Clock::new(2_000_000);
        clock.change(ClockChange {
            from_edge: 100,
            rate: 1_000_000.into(),
            phase: Some(Time::from_ns(300)),
            at: Some(Time::from_ns(40_100)),
        });
        assert_eq!(clock.time_of_edge(99), Time::from_us(49) + Time::from_ns(500));
        assert_eq!(clock.time_of_edge(100), Time::from_ns(40_300));
        assert_eq!(clock.time_of_edge(103), Time::from_ns(43_300));
    }

    /// A change with a time after the edge's puts it later, as a phase still
    /// to come does, without a phase too.
    #[test]
    fn a_change_with_a_later_time_stretches_the_cycle_to_it() {
        let mut clock = Clock::new(2_000_000);
        let at = Time::from_us(57);
        clock.change(ClockChange {
            from_edge: 100,
            rate: 1_000_000.into(),
            phase: None,
            at: Some(at),
        });
        assert_eq!(clock.time_of_edge(100), at);
        assert_eq!(clock.time_of_edge(102), at + Time::from_us(2));
    }

    /// Without the first change, edge 100 is at 50 µs, wherever its phase put
    /// it.
    #[test]
    fn a_change_replaces_one_with_a_phase_from_the_same_edge() {
        let phased = |hz: u64, us| ClockChange {
            from_edge: 100,
            rate: hz.into(),
            phase: Some(Time::from_us(us)),
            at: None,
        };
        let mut clock = Clock::new(2_000_000);
        clock.change(phased(120_000, 1_000));
        assert_eq!(clock.time_of_edge(100), Time::from_us(1_000));
        clock.set_frequency(100, 1_000_000);
        assert_eq!(clock.time_of_edge(100), Time::from_us(50));
        assert_eq!(clock.time_of_edge(101), Time::from_us(51));
        clock.change(phased(120_000, 1_000));
        clock.change(phased(250_000, 60));
        assert_eq!(clock.time_of_edge(100), Time::from_us(60));
        assert_eq!(clock.time_of_edge(99), Time::from_us(49) + Time::from_ns(500));
    }

    /// Edge 100, moved from 50 µs to 1 ms, comes at once if the change is
    /// replaced at 70 µs, and at its own time if that is at 40 µs.
    #[test]
    fn an_edge_that_a_phase_moved_does_not_come_before_the_change_is_replaced() {
        let phase = Some(Time::from_us(1_000));
        let slow = ClockChange { from_edge: 100, rate: 120_000.into(), phase, at: None };
        let fast = ClockChange { from_edge: 100, rate: 1_000_000.into(), phase: None, at: None };
        for (now, expected) in [(70, 70), (40, 50)] {
            let mut clock = Clock::new(2_000_000);
            clock.change(slow);
            clock.change_at(Time::from_us(now), fast);
            assert_eq!(clock.time_of_edge(100), Time::from_us(expected));
            assert_eq!(clock.time_of_edge(101), Time::from_us(expected + 1));
        }
    }

    /// A change from edge 11 has not come yet at edge 10. That it does not come
    /// counts, though the clock is as it was before.
    #[test]
    fn a_change_from_the_edge_before_another_replaces_it() {
        let mut clock = Clock::new(1_000_000);
        clock.set_frequency(4, 500_000);
        clock.set_frequency(11, 4_000_000);
        clock.set_frequency(10, 1_000_000);
        assert_eq!(clock.time_of_edge(10), Time::from_us(16));
        assert_eq!(clock.time_of_edge(12), Time::from_us(18));

        let mut clock = Clock::new(1_000_000);
        clock.set_frequency(1, 4_000_000);
        clock.set_frequency(0, 1_000_000);
        assert_eq!(clock.changes(), 2);
        assert_eq!(clock.time_of_edge(5), Time::from_us(5));
    }

    #[test]
    fn a_stopped_clock_keeps_its_edges_and_its_next_one_has_no_time() {
        let mut clock = Clock::new(1_000_000);
        clock.stop(10);
        assert_eq!(clock.stopped(), Some(10));
        assert_eq!(clock.changes(), 1);
        assert_eq!(clock.time_of_edge(10), Time::from_us(10));
        assert_eq!(clock.edge_at_or_after(Time::from_us(10)), 10);
        // The next edge is 11, whenever the clock starts again.
        assert_eq!(clock.edge_at_or_after(Time::from_ns(10_001)), 11);
        assert_eq!(clock.edge_at_or_after(Time::from_secs(5)), 11);
    }

    #[test]
    #[should_panic(expected = "edge 11 of a clock stopped after edge 10 has no time")]
    fn the_time_of_an_edge_a_stopped_clock_has_yet_to_reach_panics() {
        let mut clock = Clock::new(1_000_000);
        clock.stop(10);
        let _ = clock.time_of_edge(11);
    }

    /// A clock that starts again falls on its leader's edges to the
    /// picosecond, here those of 3 MHz, whose period is no whole number of
    /// picoseconds, and the time it was stopped lies between its edges.
    #[test]
    fn no_cycle_is_longer_than_the_longest() {
        let mut clock = Clock::new(3_000_000);
        clock.set_frequency(10, 7_000_000);
        // The switch stretches the cycle before edge 20, to more than a period
        // of either clock.
        let phase = Some(Time::from_ns(120));
        clock.change(ClockChange { from_edge: 20, rate: 5_000_000.into(), phase, at: None });
        let cycle = |edge| clock.time_of_edge(edge) - clock.time_of_edge(edge - 1);
        for (from, to) in [(0, 9), (2, 15), (10, 12), (12, 25), (12, 20), (20, 30), (0, 30)] {
            let longest = (from + 1..=to).map(cycle).max().unwrap();
            let bound = clock.longest_cycle(from, to);
            assert!(bound >= longest, "{from} to {to}: {longest:?}, {bound:?}");
            assert!(bound <= longest.max(Time::from_ps(200_000)) + Time::from_ps(1));
        }
        assert_eq!(clock.longest_cycle(12, 18), Time::from_ps(142_858));
    }

    #[test]
    fn a_clock_that_starts_again_falls_on_the_edges_of_the_clock_it_follows() {
        let lead = Clock::new(3_000_000);
        let mut gated = Clock::new(3_000_000);
        gated.stop(10);
        gated.follow(11, &lead, 25);
        assert_eq!(gated.stopped(), None);
        assert_eq!(gated.changes(), 2);
        assert_eq!(gated.time_of_edge(10), lead.time_of_edge(10));
        for n in [0, 1, 2, 3, 1000, 123_457] {
            let time = lead.time_of_edge(25 + n);
            assert_eq!(gated.time_of_edge(11 + n), time, "edge {}", 11 + n);
            assert_eq!(gated.edge_at_or_after(time), 11 + n);
            assert_eq!(gated.edge_at_or_after(time + Time::from_ps(1)), 12 + n);
        }
        // A time while it was stopped comes before the edge it started with.
        for time in [lead.time_of_edge(10) + Time::from_ps(1), lead.time_of_edge(17)] {
            assert_eq!(gated.edge_at_or_after(time), 11);
        }
    }

    /// The cycle that ends with the edge a clock starts again with is one
    /// period long, however long the clock was stopped, and also if the
    /// frequency changes at that edge. Any other starts with the edge before.
    #[test]
    fn the_cycle_before_a_clock_starts_again_leaves_out_the_time_it_was_stopped() {
        let mut lead = Clock::new(1_000_000);
        let mut gated = Clock::new(1_000_000);
        gated.stop(10);
        gated.follow(11, &lead, 25);
        assert_eq!(gated.cycle_start(0), Time::ZERO);
        assert_eq!(gated.cycle_start(10), Time::from_us(9));
        assert_eq!(gated.cycle_start(11), Time::from_us(24));
        assert_eq!(gated.cycle_start(12), Time::from_us(25));
        lead.set_frequency(25, 500_000);
        gated.follow(11, &lead, 25);
        assert_eq!(gated.cycle_start(11), Time::from_us(23));
        assert_eq!(gated.cycle_start(12), Time::from_us(25));
    }

    /// A clock that starts again and changes its frequency at that edge still
    /// leaves out the time it was stopped, now a period of the new
    /// frequency.
    #[test]
    fn a_clock_that_changes_its_frequency_as_it_starts_again_leaves_out_the_time_it_was_stopped() {
        let lead = Clock::new(1_000_000);
        let mut gated = Clock::new(1_000_000);
        gated.stop(10);
        gated.follow(11, &lead, 25);
        gated.set_frequency(11, 2_000_000);
        assert_eq!(gated.cycle_start(11), Time::from_ns(24_500));
        assert_eq!(gated.cycle_start(12), Time::from_us(25));
    }

    /// A clock that does not stop has each cycle start with the edge before,
    /// also when it becomes faster.
    #[test]
    fn a_cycle_at_a_change_to_a_higher_frequency_starts_with_the_edge_before() {
        let mut clock = Clock::new(1_000_000);
        clock.set_frequency(10, 2_000_000);
        assert_eq!(clock.cycle_start(10), Time::from_us(9));
        assert_eq!(clock.cycle_start(11), Time::from_us(10));
    }

    /// A clock that follows one which has a phase of its own takes that
    /// phase too.
    #[test]
    fn a_clock_follows_the_phase_of_the_clock_it_follows() {
        let mut lead = Clock::new(2_000_000);
        lead.change(ClockChange {
            from_edge: 100,
            rate: 120_000.into(),
            phase: Some(Time::from_us(3)),
            at: None,
        });
        let mut gated = Clock::new(2_000_000);
        gated.follow(40, &lead, 40);
        gated.follow(100, &lead, 100);
        for edge in [0, 39, 40, 99, 100, 101, 5000] {
            assert_eq!(gated.time_of_edge(edge), lead.time_of_edge(edge), "edge {edge}");
        }
    }

    /// A gated clock keeps in step with the clock that it gates when that
    /// one changes its frequency, by following it from the change.
    #[test]
    fn a_gated_clock_follows_a_frequency_change_of_its_leader() {
        let mut lead = Clock::new(16_000_000);
        let mut gated = Clock::new(16_000_000);
        gated.stop(10);
        gated.follow(11, &lead, 50);
        lead.set_frequency(200, 1_000_000);
        gated.follow(161, &lead, 200);
        for n in [0, 1, 7, 1000] {
            assert_eq!(gated.time_of_edge(161 + n), lead.time_of_edge(200 + n));
        }
        assert_eq!(gated.hz(), 1_000_000);
    }

    /// A clock that stops again before the edge it started again with
    /// never has that edge, and is as it was before it started.
    #[test]
    fn a_clock_that_stops_before_the_edge_it_started_with_never_has_it() {
        let lead = Clock::new(3_000_000);
        let mut gated = Clock::new(3_000_000);
        gated.stop(10);
        gated.follow(11, &lead, 25);
        gated.stop(10);
        assert_eq!(gated.stopped(), Some(10));
        assert_eq!(gated.edge_at_or_after(lead.time_of_edge(30)), 11);
        gated.follow(11, &lead, 40);
        assert_eq!(gated.time_of_edge(11), lead.time_of_edge(40));
    }

    #[test]
    #[should_panic(expected = "a clock's past cannot be changed")]
    fn a_clock_cannot_stop_before_its_latest_change() {
        let mut clock = Clock::new(1_000_000);
        clock.set_frequency(20, 2_000_000);
        clock.stop(18);
    }

    #[test]
    #[should_panic(expected = "a clock starts again with the edge after its last")]
    fn a_stopped_clock_starts_again_only_with_the_edge_after_its_last() {
        let lead = Clock::new(1_000_000);
        let mut gated = Clock::new(1_000_000);
        gated.stop(10);
        gated.follow(12, &lead, 20);
    }

    #[test]
    #[should_panic(expected = "a clock's edges come one after another")]
    fn a_clock_cannot_follow_edges_from_before_its_own() {
        let lead = Clock::new(1_000_000);
        let mut gated = Clock::new(1_000_000);
        gated.stop(10);
        gated.follow(11, &lead, 10);
    }

    #[test]
    #[should_panic(expected = "a stopped clock has no frequency to change")]
    fn a_stopped_clock_cannot_change_its_frequency() {
        let mut clock = Clock::new(1_000_000);
        clock.stop(10);
        clock.set_frequency(11, 2_000_000);
    }

    #[test]
    #[should_panic(expected = "a stopped clock cannot stop again")]
    fn a_stopped_clock_cannot_stop_again() {
        let mut clock = Clock::new(1_000_000);
        clock.stop(10);
        clock.stop(12);
    }

    #[test]
    #[should_panic(expected = "a stopped clock leads none")]
    fn a_clock_cannot_follow_a_stopped_one_past_its_last_edge() {
        let mut lead = Clock::new(1_000_000);
        lead.stop(10);
        let mut gated = Clock::new(1_000_000);
        gated.follow(5, &lead, 11);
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
