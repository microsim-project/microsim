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
//! [`crate::clk`]. It is ready after its start-up time, and has its first
//! edge then. It stops once no user needs it, and a reset stops it, as it
//! stops the watchdog.
//!
//! It is a clock domain of the chip (see [`microsim_core::chip::Domains`]),
//! which the watchdog, the auto-wakeup unit and the beeper are in, so that
//! they count its edges. [`hold`] and [`release`] start and stop it.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::Time;

use crate::shared::Shared;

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

/// Who needs the oscillator, in what an STM8's peripherals share. Its edges
/// are its clock domain's.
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
    /// Returns when it is ready.
    fn start(&mut self, now: Time, user: User) -> Time {
        self.users |= user.bit();
        *self.started.get_or_insert(now) + self.lsi.start_up
    }

    /// `user` no longer needs the oscillator: stop it if no other user
    /// does. Returns whether it is stopped.
    fn release(&mut self, user: User) -> bool {
        self.users &= !user.bit();
        if self.users == 0 {
            self.started = None;
        }
        self.users == 0
    }

    /// Its frequency.
    pub fn hz(&self) -> u64 {
        self.lsi.hz
    }

    /// When the oscillator is ready, while it runs.
    pub fn ready_at(&self) -> Option<Time> {
        self.started.map(|started| started + self.lsi.start_up)
    }
}

/// Have the LSI run for `user` from the time being processed: it starts,
/// unless it runs, and has its first edge once it is ready.
pub fn hold(cx: &mut BusCx, user: User) {
    let now = cx.time();
    let shared = cx.shared_mut::<Shared>();
    let (domain, ready) = (shared.domains.lsi, shared.lsi.start(now, user));
    cx.start_oscillator(domain, ready);
}

/// Let the LSI go for `user`: it stops if no other user needs it.
pub fn release(cx: &mut BusCx, user: User) {
    let shared = cx.shared_mut::<Shared>();
    let domain = shared.domains.lsi;
    if shared.lsi.release(user) {
        cx.stop_oscillator(domain);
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

    /// The oscillator runs while any user needs it, and starts again, with
    /// its start-up time, once one needs it after it stopped.
    #[test]
    fn it_runs_while_a_user_needs_it() {
        let mut lsi = Oscillator::new(Lsi::TYPICAL);
        assert_eq!(lsi.start(Time::ZERO, User::Iwdg), Time::from_us(7));
        assert_eq!(lsi.start(Time::from_us(20), User::Awu), Time::from_us(7), "it runs");
        assert!(!lsi.release(User::Awu), "the IWDG needs it");
        assert_eq!(lsi.ready_at(), Some(Time::from_us(7)));
        assert!(lsi.release(User::Iwdg));
        assert_eq!(lsi.ready_at(), None);
        assert_eq!(lsi.start(Time::from_us(30), User::Awu), Time::from_us(37));
        assert_eq!(lsi.ready_at(), Some(Time::from_us(37)));
    }
}
