//! An oscillator of an STM32, the LSI, the LSE or the HSE, as its
//! peripherals share it.
//!
//! It runs while someone asks for it, and is ready after its start-up time.
//! Its edges count from then. After it stops, its ready flag stays set for a
//! number of its cycles, which differs between the oscillators.

use microsim_core::sim::Time;

/// Who asks for an oscillator to run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Requester {
    /// RCC: RCC_CSR2's LSION, RCC_CSR1's LSEON or RCC_CR's HSEON.
    Rcc,
    /// The independent watchdog, once started.
    Iwdg,
    /// The RTC, while RCC_CSR1 gives it the oscillator and enables its clock.
    Rtc,
    /// RCC, while the oscillator is the system clock.
    SysClk,
}

/// An oscillator, in what an STM32's peripherals share.
#[derive(Clone, Debug)]
pub struct Oscillator {
    hz: u64,
    /// What its clock is divided by.
    divider: u64,
    /// From asking for it to its ready flag.
    start_up: Time,
    /// The cycles for which the ready flag stays set after it stops.
    stop_cycles: u64,
    by_rcc: bool,
    by_iwdg: bool,
    by_rtc: bool,
    by_sysclk: bool,
    /// When it last started, while it runs.
    started: Option<Time>,
    /// Until when the ready flag stays set after it last stopped.
    ready_until: Time,
}

impl Oscillator {
    /// An oscillator of `hz`, off, which is ready `start_up` after it starts,
    /// and whose ready flag stays set for `stop_cycles` of its cycles after it
    /// stops.
    pub fn new(hz: u64, start_up: Time, stop_cycles: u64) -> Self {
        Oscillator {
            hz,
            divider: 1,
            start_up,
            stop_cycles,
            by_rcc: false,
            by_iwdg: false,
            by_rtc: false,
            by_sysclk: false,
            started: None,
            ready_until: Time::ZERO,
        }
    }

    /// The oscillator, but with its ready flag set for `stop_cycles` of its
    /// cycles after it stops.
    pub fn with_stop_cycles(self, stop_cycles: u64) -> Self {
        Oscillator { stop_cycles, ..self }
    }

    /// The frequency of its clock, rounded down to a hertz if it is divided.
    pub fn hz(&self) -> u64 {
        self.hz / self.divider
    }

    /// Divide its clock by `divider`, while it is off. The ready flag still
    /// goes by the oscillator's own cycles.
    pub fn divider_set(&mut self, divider: u64) {
        self.divider = divider;
    }

    /// `by` asks for the oscillator to run or no longer asks, at `now`.
    pub fn request(&mut self, by: Requester, on: bool, now: Time) {
        match by {
            Requester::Rcc => self.by_rcc = on,
            Requester::Iwdg => self.by_iwdg = on,
            Requester::Rtc => self.by_rtc = on,
            Requester::SysClk => self.by_sysclk = on,
        }
        let wanted = self.by_rcc || self.by_iwdg || self.by_rtc || self.by_sysclk;
        match (self.started, wanted) {
            (None, true) => {
                self.started = Some(now);
                self.ready_until = Time::ZERO;
            }
            (Some(_), false) => {
                if self.ready(now) {
                    self.ready_until = now + self.period() * self.stop_cycles;
                }
                self.started = None;
            }
            _ => {}
        }
    }

    /// Nobody asks for the oscillator any more, and its ready flag is clear, as
    /// after a reset.
    pub fn halt(&mut self) {
        let off = Oscillator::new(self.hz, self.start_up, self.stop_cycles);
        *self = Oscillator { divider: self.divider, ..off };
    }

    /// Whether the independent watchdog asks for the oscillator.
    pub fn runs_watchdog(&self) -> bool {
        self.by_iwdg
    }

    /// `by` asks for the oscillator at `now`. If it has stopped but its ready
    /// flag is still set, it starts as the flag drops, and the flag stays set
    /// until then.
    pub fn request_after_drop(&mut self, by: Requester, now: Time) {
        let until = self.ready_until;
        let stopped = self.started.is_none();
        self.request(by, true, now);
        if stopped && now < until {
            self.started = Some(until);
            self.ready_until = until;
        }
    }

    /// When the oscillator last started, while it runs.
    pub fn started(&self) -> Option<Time> {
        self.started
    }

    /// `by` asks for the oscillator, which has run since `started`, as it
    /// did before a reset that put the shared state back.
    pub fn resume(&mut self, by: Requester, started: Time) {
        self.request(by, true, started);
        self.started = Some(started);
    }

    /// One period before the divider, rounded down to a picosecond.
    fn period(&self) -> Time {
        Time::from_ps(1_000_000_000_000 / self.hz)
    }

    /// When the oscillator is ready, while it runs.
    pub fn ready_at(&self) -> Option<Time> {
        self.started.map(|started| started + self.start_up)
    }

    /// The ready flag at `now`.
    pub fn ready(&self, now: Time) -> bool {
        match self.ready_at() {
            Some(ready) => now >= ready || now < self.ready_until,
            None => now < self.ready_until,
        }
    }

    /// The time of edge `k`, counting from the edge at which the oscillator
    /// became ready, while it runs.
    pub fn edge(&self, k: u64) -> Option<Time> {
        let ps = u128::from(k) * 1_000_000_000_000 / u128::from(self.hz());
        Some(self.ready_at()? + Time::from_ps(u64::try_from(ps).ok()?))
    }

    /// The last edge at or before `time`, if one is, while it runs.
    pub fn edge_at_or_before(&self, time: Time) -> Option<u64> {
        let ready = self.ready_at()?;
        if time < ready {
            return None;
        }
        let ps = u128::from((time - ready).as_ps());
        let mut k = u64::try_from(ps * u128::from(self.hz()) / 1_000_000_000_000).ok()?;
        // The edges are rounded down to a picosecond, so k may be one short.
        while self.edge(k + 1).is_some_and(|edge| edge <= time) {
            k += 1;
        }
        Some(k)
    }

    /// The first edge at or after `time`, while it runs.
    pub fn edge_at_or_after(&self, time: Time) -> Option<u64> {
        match self.edge_at_or_before(time) {
            Some(k) if self.edge(k) == Some(time) => Some(k),
            Some(k) => Some(k + 1),
            None => self.ready_at().map(|_| 0),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The ready flag rises at the start-up time and stays set for the
    /// oscillator's stop cycles after it stops.
    #[test]
    fn the_ready_flag_follows_start_up_and_the_stop_cycles() {
        let mut osc = Oscillator::new(1_000_000, Time::from_us(5), 4);
        let us = Time::from_us;
        osc.request(Requester::Rcc, true, us(10));
        assert!(!osc.ready(Time::from_ns(14_999)));
        assert!(osc.ready(us(15)));
        osc.request(Requester::Rcc, false, us(20));
        assert!(osc.ready(Time::from_ns(23_999)));
        assert!(!osc.ready(us(24)));
    }

    /// A divided clock has fewer edges, and the ready flag drops as before.
    #[test]
    fn a_divider_leaves_the_ready_flag_alone() {
        let mut osc = Oscillator::new(32_000, Time::from_us(230), 3);
        osc.divider_set(128);
        assert_eq!(osc.hz(), 250);
        osc.request(Requester::Rcc, true, Time::ZERO);
        assert_eq!(osc.edge(1), Some(Time::from_us(4230)));
        assert_eq!(osc.edge_at_or_before(Time::from_us(8229)), Some(1));
        osc.request(Requester::Rcc, false, Time::from_ms(10));
        assert!(osc.ready(Time::from_us(10_093)));
        assert!(!osc.ready(Time::from_us(10_094)));
        osc.halt();
        assert_eq!(osc.hz(), 250);
    }

    /// Asked for again while its ready flag is still set, the oscillator
    /// starts as the flag drops, and the flag stays set until then.
    #[test]
    fn asked_for_after_a_stop_it_starts_as_the_flag_drops() {
        let mut osc = Oscillator::new(1_000_000, Time::from_us(5), 4);
        osc.request(Requester::Rcc, true, Time::ZERO);
        osc.request(Requester::Rcc, false, Time::from_us(10));
        osc.request_after_drop(Requester::Rcc, Time::from_us(12));
        assert!(osc.ready(Time::from_us(13)));
        assert!(!osc.ready(Time::from_us(14)));
        assert_eq!(osc.ready_at(), Some(Time::from_us(19)));
        assert!(osc.ready(Time::from_us(19)));
    }

    /// An oscillator stopped before it was ready does not show ready.
    #[test]
    fn stopping_before_ready_leaves_the_flag_clear() {
        let mut osc = Oscillator::new(1_000_000, Time::from_us(5), 4);
        osc.request(Requester::Rcc, true, Time::ZERO);
        osc.request(Requester::Rcc, false, Time::from_us(2));
        assert!(!osc.ready(Time::from_us(3)));
    }

    /// The oscillator runs while anyone asks for it.
    #[test]
    fn the_oscillator_runs_while_anyone_asks() {
        let mut osc = Oscillator::new(32_000, Time::from_us(80), 3);
        osc.request(Requester::Rcc, true, Time::ZERO);
        osc.request(Requester::Iwdg, true, Time::from_us(5));
        osc.request(Requester::Rcc, false, Time::from_us(10));
        assert!(osc.ready(Time::from_ms(1)));
        assert_eq!(osc.ready_at(), Some(Time::from_us(80)), "it kept running");
    }

    /// Edges are a period apart from the edge at which the oscillator was
    /// ready, even when a period is no whole number of picoseconds.
    #[test]
    fn edges_count_from_ready() {
        let mut osc = Oscillator::new(30_000, Time::from_us(80), 3);
        assert_eq!(osc.edge(0), None, "not running");
        osc.request(Requester::Iwdg, true, Time::ZERO);
        let ready = Time::from_us(80);
        assert_eq!(osc.edge(0), Some(ready));
        assert_eq!(osc.edge(3), Some(ready + Time::from_us(100)));
        assert_eq!(osc.edge(1), Some(ready + Time::from_ps(33_333_333)));
        assert_eq!(osc.edge_at_or_before(ready + Time::from_ps(33_333_333)), Some(1));
        assert_eq!(osc.edge_at_or_before(ready + Time::from_ps(33_333_332)), Some(0));
        assert_eq!(osc.edge_at_or_after(ready + Time::from_ps(33_333_334)), Some(2));
        assert_eq!(osc.edge_at_or_after(Time::ZERO), Some(0));
        assert_eq!(osc.edge_at_or_before(Time::ZERO), None);
    }
}
