//! The LSI, the low-speed internal RC oscillator of an STM32C0: RM0490 rev 6
//! section 6.2.5. It clocks the independent watchdog.
//!
//! Its frequency and start-up time differ from chip to chip and with voltage
//! and temperature, so a test chooses them, within what DS13867 rev 4 table
//! 42 allows. [`Lsi::TYPICAL`] is the default.
//!
//! The oscillator runs while RCC_CSR2's LSION asks for it, or the
//! independent watchdog does, which forces it on once started (section
//! 6.2.12). It is ready after its start-up time, and its edges count from
//! then. After it is switched off, LSIRDY "goes low after 3 LSI oscillator
//! clock cycles" (section 6.4.23).
// TODO: measure on hardware: the start-up time, which DS13867 rev 4 table 42
// gives as 80 µs typical and 130 µs at most, against LSIRDY.

use microsim_core::sim::Time;

/// The LSI's frequency and start-up time, as a test chooses them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lsi {
    pub hz: u64,
    /// tSU(LSI), from switching it on to LSIRDY.
    pub start_up: Time,
}

impl Lsi {
    /// DS13867 rev 4 table 42: 32 kHz and tSU(LSI) 80 µs, typical.
    pub const TYPICAL: Lsi = Lsi { hz: 32_000, start_up: Time::from_us(80) };

    /// DS13867 rev 4 table 42: the lowest frequency over voltage and
    /// temperature.
    pub const MIN_HZ: u64 = 29_500;

    /// DS13867 rev 4 table 42: the highest frequency over voltage and
    /// temperature.
    pub const MAX_HZ: u64 = 34_000;

    /// DS13867 rev 4 table 42: the longest tSU(LSI).
    pub const MAX_START_UP: Time = Time::from_us(130);

    /// Why the datasheet rules this choice out, if it does.
    pub fn check(self) -> Result<(), String> {
        if !(Lsi::MIN_HZ..=Lsi::MAX_HZ).contains(&self.hz) {
            return Err(format!(
                "an LSI of {} Hz, outside the {} to {} Hz of DS13867 rev 4 table 42",
                self.hz,
                Lsi::MIN_HZ,
                Lsi::MAX_HZ
            ));
        }
        if self.start_up > Lsi::MAX_START_UP {
            return Err(format!(
                "an LSI start-up time of {}, above the {} of DS13867 rev 4 table 42",
                self.start_up,
                Lsi::MAX_START_UP
            ));
        }
        Ok(())
    }
}

impl Default for Lsi {
    fn default() -> Self {
        Lsi::TYPICAL
    }
}

/// Who asks for the oscillator to run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Requester {
    /// RCC_CSR2's LSION.
    Rcc,
    /// The independent watchdog, once started.
    Iwdg,
    /// The RTC, while RCC_CSR1 gives it the LSI and enables its clock.
    Rtc,
}

/// The oscillator, in what an STM32's peripherals share.
#[derive(Clone, Debug)]
pub struct Oscillator {
    lsi: Lsi,
    by_rcc: bool,
    by_iwdg: bool,
    by_rtc: bool,
    /// When it last started, while it runs.
    started: Option<Time>,
    /// Until when LSIRDY stays set after it last stopped.
    ready_until: Time,
}

impl Oscillator {
    /// The oscillator `lsi`, off.
    pub fn new(lsi: Lsi) -> Self {
        Oscillator {
            lsi,
            by_rcc: false,
            by_iwdg: false,
            by_rtc: false,
            started: None,
            ready_until: Time::ZERO,
        }
    }

    pub fn lsi(&self) -> Lsi {
        self.lsi
    }

    /// `by` asks for the oscillator to run or no longer asks, at `now`.
    pub fn request(&mut self, by: Requester, on: bool, now: Time) {
        match by {
            Requester::Rcc => self.by_rcc = on,
            Requester::Iwdg => self.by_iwdg = on,
            Requester::Rtc => self.by_rtc = on,
        }
        let wanted = self.by_rcc || self.by_iwdg || self.by_rtc;
        match (self.started, wanted) {
            (None, true) => self.started = Some(now),
            (Some(_), false) => {
                if self.ready(now) {
                    self.ready_until = now + self.period() * 3;
                }
                self.started = None;
            }
            _ => {}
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

    /// One period, rounded down to a picosecond.
    fn period(&self) -> Time {
        Time::from_ps(1_000_000_000_000 / self.lsi.hz)
    }

    /// When the oscillator is ready, while it runs.
    pub fn ready_at(&self) -> Option<Time> {
        self.started.map(|started| started + self.lsi.start_up)
    }

    /// LSIRDY at `now`.
    pub fn ready(&self, now: Time) -> bool {
        match self.ready_at() {
            Some(ready) => now >= ready,
            None => now < self.ready_until,
        }
    }

    /// The time of edge `k`, counting from the edge at which the oscillator
    /// became ready, while it runs.
    pub fn edge(&self, k: u64) -> Option<Time> {
        let ps = u128::from(k) * 1_000_000_000_000 / u128::from(self.lsi.hz);
        Some(self.ready_at()? + Time::from_ps(u64::try_from(ps).ok()?))
    }

    /// The last edge at or before `time`, if one is, while it runs.
    pub fn edge_at_or_before(&self, time: Time) -> Option<u64> {
        let ready = self.ready_at()?;
        if time < ready {
            return None;
        }
        let ps = u128::from((time - ready).as_ps());
        let mut k = u64::try_from(ps * u128::from(self.lsi.hz) / 1_000_000_000_000).ok()?;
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

    /// DS13867 rev 4 table 42: from 29.5 to 34 kHz, and a start-up time of
    /// 130 µs at most.
    #[test]
    fn a_choice_outside_the_datasheet_is_refused() {
        assert_eq!(Lsi::TYPICAL.check(), Ok(()));
        for hz in [Lsi::MIN_HZ, Lsi::MAX_HZ] {
            assert_eq!(Lsi { hz, ..Lsi::TYPICAL }.check(), Ok(()));
        }
        assert!(Lsi { hz: 29_499, ..Lsi::TYPICAL }.check().is_err());
        assert!(Lsi { hz: 34_001, ..Lsi::TYPICAL }.check().is_err());
        let slow = Lsi { start_up: Time::from_us(131), ..Lsi::TYPICAL };
        assert!(slow.check().unwrap_err().contains("start-up"));
    }

    /// RM0490 rev 6 section 6.4.23: LSIRDY is set once the oscillator is
    /// stable, and "After the LSION bit is cleared, LSIRDY goes low after 3
    /// LSI oscillator clock cycles."
    #[test]
    fn lsirdy_follows_the_start_up_time_and_drops_three_cycles_after_stopping() {
        let mut lsi = Oscillator::new(Lsi::TYPICAL);
        let us = Time::from_us;
        lsi.request(Requester::Rcc, true, us(10));
        assert!(!lsi.ready(us(89)));
        assert!(lsi.ready(us(90)));
        lsi.request(Requester::Rcc, false, us(200));
        assert!(lsi.ready(us(200) + Time::from_ns(93_749)));
        assert!(!lsi.ready(us(200) + Time::from_ns(93_750)));
    }

    /// RM0490 rev 6 section 6.2.12: once the watchdog asks for it, clearing
    /// LSION does not stop the oscillator.
    #[test]
    fn the_watchdog_keeps_the_oscillator_running() {
        let mut lsi = Oscillator::new(Lsi::TYPICAL);
        lsi.request(Requester::Rcc, true, Time::ZERO);
        lsi.request(Requester::Iwdg, true, Time::from_us(5));
        lsi.request(Requester::Rcc, false, Time::from_us(10));
        assert!(lsi.ready(Time::from_ms(1)));
        assert_eq!(lsi.ready_at(), Some(Time::from_us(80)), "it kept running");
    }

    /// Edges are a period apart from the edge at which the oscillator was
    /// ready, even when a period is no whole number of picoseconds.
    #[test]
    fn edges_count_from_ready() {
        let mut lsi = Oscillator::new(Lsi { hz: 30_000, ..Lsi::TYPICAL });
        assert_eq!(lsi.edge(0), None, "not running");
        lsi.request(Requester::Iwdg, true, Time::ZERO);
        let ready = Time::from_us(80);
        assert_eq!(lsi.edge(0), Some(ready));
        assert_eq!(lsi.edge(3), Some(ready + Time::from_us(100)));
        assert_eq!(lsi.edge(1), Some(ready + Time::from_ps(33_333_333)));
        assert_eq!(lsi.edge_at_or_before(ready + Time::from_ps(33_333_333)), Some(1));
        assert_eq!(lsi.edge_at_or_before(ready + Time::from_ps(33_333_332)), Some(0));
        assert_eq!(lsi.edge_at_or_after(ready + Time::from_ps(33_333_334)), Some(2));
        assert_eq!(lsi.edge_at_or_after(Time::ZERO), Some(0));
        assert_eq!(lsi.edge_at_or_before(Time::ZERO), None);
    }
}
