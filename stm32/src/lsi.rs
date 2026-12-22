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

use crate::oscillator::Oscillator;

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

    /// Why the STM32's datasheet rules this choice out, if it does.
    pub fn check(self) -> Result<(), String> {
        Limits::STM32.check(self)
    }

    /// The oscillator, off. LSIRDY "goes low after 3 LSI oscillator clock
    /// cycles" (RM0490 rev 6 section 6.4.23).
    pub fn oscillator(self) -> Oscillator {
        Oscillator::new(self.hz, self.start_up, 3)
    }
}

/// What a family's datasheet gives for its LSI.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Limits {
    /// The LSI of a chip that a test chooses none for.
    pub typical: Lsi,
    /// The lowest frequency over voltage and temperature.
    pub min_hz: u64,
    /// The highest frequency over voltage and temperature.
    pub max_hz: u64,
    /// The longest start-up time, if the datasheet gives one.
    pub max_start_up: Option<Time>,
    /// The document and table that say so, such as `"DS13867 rev 4 table 42"`.
    pub source: &'static str,
}

impl Limits {
    /// DS13867 rev 4 table 42.
    pub const STM32: Limits = Limits {
        typical: Lsi::TYPICAL,
        min_hz: Lsi::MIN_HZ,
        max_hz: Lsi::MAX_HZ,
        max_start_up: Some(Lsi::MAX_START_UP),
        source: "DS13867 rev 4 table 42",
    };

    /// Why the datasheet rules `lsi` out, if it does.
    pub fn check(&self, lsi: Lsi) -> Result<(), String> {
        let Limits { min_hz, max_hz, source, .. } = self;
        if !(*min_hz..=*max_hz).contains(&lsi.hz) {
            return Err(format!(
                "an LSI of {} Hz, outside the {min_hz} to {max_hz} Hz of {source}",
                lsi.hz
            ));
        }
        if let Some(longest) = self.max_start_up.filter(|&longest| lsi.start_up > longest) {
            return Err(format!(
                "an LSI start-up time of {}, above the {longest} of {source}",
                lsi.start_up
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::oscillator::Requester;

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
        let mut lsi = Lsi::TYPICAL.oscillator();
        let us = Time::from_us;
        lsi.request(Requester::Rcc, true, us(10));
        assert!(!lsi.ready(us(89)));
        assert!(lsi.ready(us(90)));
        lsi.request(Requester::Rcc, false, us(200));
        assert!(lsi.ready(us(200) + Time::from_ns(93_749)));
        assert!(!lsi.ready(us(200) + Time::from_ns(93_750)));
    }
}
