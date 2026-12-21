//! The LSI, the low-speed internal RC oscillator of 128 kHz. RM0016 rev 14,
//! section 9.1.3. It clocks the independent watchdog, the auto-wakeup unit
//! and the beeper, and can be the master clock.
//!
//! Its frequency differs from chip to chip and with voltage and
//! temperature, so a test chooses it, within what the datasheets allow.
//! [`Lsi::TYPICAL`] is the default.
//!
//! The oscillator runs while one of its users needs it: once the
//! independent watchdog is started, which forces it on (RM0016 rev 14 table
//! 20 note 2: "If activated, BEEP or IWDG stay switched on. In this case,
//! the LSI clock is forced to run."), once the beeper is enabled, and in
//! Active-halt mode, in which "Only the LSI RC or HSE oscillators are
//! running to drive the AWU counters" (section 10.2.3), and while the clock
//! controller needs it: for CLK_ICKR.LSIEN, or as the master clock, see
//! [`crate::clk`]. It is ready after its start-up time, and its edges count
//! from then. It stops once no user needs it, and a reset stops it, as it
//! stops the watchdog.

use microsim_core::sim::Time;

/// The LSI's frequency and start-up time, as a test chooses them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lsi {
    pub hz: u64,
    /// tsu(LSI), from switching it on to the first edge.
    pub start_up: Time,
}

impl Lsi {
    /// 128 kHz, the typical fLSI of DS6120 rev 15 table 35, DS7147 rev 10
    /// table 35, DS5855 rev 16 table 34 and DS5839 rev 13 table 34, and the
    /// longest tsu(LSI), 7 µs, as none of them gives a typical one.
    pub const TYPICAL: Lsi = Lsi { hz: 128_000, start_up: Lsi::MAX_START_UP };

    /// The lowest fLSI: 110 kHz in DS6120 rev 15, DS5855 rev 16 and DS5839
    /// rev 13. DS7147 rev 10 gives only the typical value.
    pub const MIN_HZ: u64 = 110_000;

    /// The highest fLSI: 146 kHz in DS5839 rev 13, where DS6120 rev 15 and
    /// DS5855 rev 16 give 150 kHz. The model takes the lower, which every
    /// datasheet allows.
    pub const MAX_HZ: u64 = 146_000;

    /// The longest tsu(LSI), the LSI oscillator wakeup time, in each of the
    /// datasheets.
    pub const MAX_START_UP: Time = Time::from_us(7);

    /// Why the datasheets rule this choice out, if they do.
    pub fn check(self) -> Result<(), String> {
        if !(Lsi::MIN_HZ..=Lsi::MAX_HZ).contains(&self.hz) {
            return Err(format!(
                "an LSI of {} Hz, outside the {} to {} Hz of the datasheets",
                self.hz,
                Lsi::MIN_HZ,
                Lsi::MAX_HZ
            ));
        }
        if self.start_up > Lsi::MAX_START_UP {
            return Err(format!(
                "an LSI start-up time of {}, above the {} of the datasheets",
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

/// What needs the oscillator to run.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum User {
    /// The independent watchdog, once it is started.
    Iwdg,
    /// The auto-wakeup unit, in Active-halt mode.
    Awu,
    /// The beeper, while BEEPEN is set.
    Beep,
    /// The clock controller, while CLK_ICKR.LSIEN is set, or while the LSI
    /// is the master clock or the target of a switch.
    Clk,
}

impl User {
    fn bit(self) -> u8 {
        match self {
            User::Iwdg => 1 << 0,
            User::Awu => 1 << 1,
            User::Beep => 1 << 2,
            User::Clk => 1 << 3,
        }
    }
}

/// The oscillator, in what an STM8's peripherals share.
#[derive(Clone, Debug)]
pub struct Oscillator {
    lsi: Lsi,
    /// When it started, while it runs.
    started: Option<Time>,
    /// The users that need it, one bit each.
    users: u8,
}

impl Oscillator {
    /// The oscillator `lsi`, off.
    pub fn new(lsi: Lsi) -> Self {
        Oscillator { lsi, started: None, users: 0 }
    }

    /// `user` needs the oscillator from `now`: start it, unless it runs.
    pub fn start(&mut self, now: Time, user: User) {
        self.users |= user.bit();
        self.started.get_or_insert(now);
    }

    /// `user` no longer needs the oscillator: stop it if no other user
    /// does.
    pub fn release(&mut self, user: User) {
        self.users &= !user.bit();
        if self.users == 0 {
            self.started = None;
        }
    }

    /// Its frequency.
    pub fn hz(&self) -> u64 {
        self.lsi.hz
    }

    /// When the oscillator is ready, while it runs.
    pub fn ready_at(&self) -> Option<Time> {
        self.started.map(|started| started + self.lsi.start_up)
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

    /// The first edge after `time`, while it runs: edge 0 while it starts.
    pub fn edge_after(&self, time: Time) -> Option<u64> {
        self.ready_at()?;
        Some(self.edge_at_or_before(time).map_or(0, |k| k + 1))
    }

    /// The first edge at or after `time`, while it runs: edge 0 while it
    /// starts.
    pub fn edge_at_or_after(&self, time: Time) -> Option<u64> {
        let k = self.edge_after(time)?;
        Some(if k > 0 && self.edge(k - 1) == Some(time) { k - 1 } else { k })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// DS6120 rev 15 table 35: from 110 to 150 kHz, and DS5839 rev 13 table
    /// 34: to 146 kHz. tsu(LSI) is 7 µs at most in both.
    #[test]
    fn a_choice_outside_the_datasheets_is_refused() {
        assert_eq!(Lsi::TYPICAL.check(), Ok(()));
        assert_eq!(Lsi::TYPICAL, Lsi { hz: 128_000, start_up: Time::from_us(7) });
        for hz in [Lsi::MIN_HZ, Lsi::MAX_HZ] {
            assert_eq!(Lsi { hz, ..Lsi::TYPICAL }.check(), Ok(()));
        }
        assert!(Lsi { hz: 109_999, ..Lsi::TYPICAL }.check().is_err());
        assert!(Lsi { hz: 146_001, ..Lsi::TYPICAL }.check().is_err());
        let slow = Lsi { start_up: Time::from_us(8), ..Lsi::TYPICAL };
        assert!(slow.check().unwrap_err().contains("start-up"));
    }

    /// Edges are a period apart from the edge at which the oscillator was
    /// ready, even when a period is no whole number of picoseconds.
    #[test]
    fn edges_count_from_ready() {
        let mut lsi = Oscillator::new(Lsi { hz: 120_000, ..Lsi::TYPICAL });
        assert_eq!(lsi.edge(0), None, "not running");
        lsi.start(Time::from_us(3), User::Iwdg);
        lsi.start(Time::from_us(5), User::Awu);
        let ready = Time::from_us(10);
        assert_eq!(lsi.ready_at(), Some(ready), "started once");
        assert_eq!(lsi.edge(0), Some(ready));
        assert_eq!(lsi.edge(3), Some(ready + Time::from_us(25)));
        assert_eq!(lsi.edge(1), Some(ready + Time::from_ps(8_333_333)));
        assert_eq!(lsi.edge_at_or_before(ready + Time::from_ps(8_333_333)), Some(1));
        assert_eq!(lsi.edge_at_or_before(ready + Time::from_ps(8_333_332)), Some(0));
        assert_eq!(lsi.edge_after(ready + Time::from_ps(8_333_333)), Some(2));
        assert_eq!(lsi.edge_after(Time::ZERO), Some(0));
        assert_eq!(lsi.edge_at_or_before(Time::ZERO), None);
        assert_eq!(lsi.edge_at_or_after(ready + Time::from_ps(8_333_333)), Some(1));
        assert_eq!(lsi.edge_at_or_after(ready + Time::from_ps(8_333_334)), Some(2));
        assert_eq!(lsi.edge_at_or_after(Time::ZERO), Some(0));
    }

    /// The oscillator runs while any user needs it, and starts again, with
    /// its start-up time, once one needs it after it stopped.
    #[test]
    fn it_runs_while_a_user_needs_it() {
        let mut lsi = Oscillator::new(Lsi::TYPICAL);
        lsi.start(Time::ZERO, User::Iwdg);
        lsi.start(Time::from_us(20), User::Awu);
        lsi.release(User::Awu);
        assert_eq!(lsi.ready_at(), Some(Time::from_us(7)), "the IWDG needs it");
        lsi.release(User::Iwdg);
        assert_eq!(lsi.ready_at(), None);
        lsi.start(Time::from_us(30), User::Awu);
        assert_eq!(lsi.ready_at(), Some(Time::from_us(37)));
    }
}
