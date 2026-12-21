//! The HSE, the high-speed external crystal oscillator: RM0490 rev 6 section
//! 6.2.1 on the C0, RM0444 rev 6 section 5.2.1 on the G0. It can be the
//! system clock, and on the G0 the PLL's input.
//!
//! A 4 to 48 MHz crystal on the HSE's pins, which a board may have:
//! [`crate::Config::hse`] says that it does, and at what frequency. Its
//! start-up time "can vary significantly with the crystal manufacturer"
//! (DS12232 rev 5 and DS13867 rev 4, table 39 note 4), so a test chooses it.
//! [`Hse::TYPICAL`] has the datasheets'.
//!
//! RCC_CR's HSEON starts the oscillator, and HSERDY rises after its start-up
//! time. "Once the HSEON bit is cleared, HSERDY goes low after 6 HSE clock
//! cycles" (RM0444 section 5.4.1, RM0490 section 6.4.1). The model gives the
//! pins to the crystal whenever the board has one.
// TODO: measure on hardware: the start-up time of the Nucleo's crystal
// against HSERDY.

use microsim_core::sim::Time;

use crate::oscillator::Oscillator;

/// The HSE crystal on the board, as a test chooses it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hse {
    /// fOSC_IN, the crystal's frequency.
    pub hz: u64,
    /// tSU(HSE), from HSEON to HSERDY.
    pub start_up: Time,
}

impl Hse {
    /// DS12232 rev 5 and DS13867 rev 4, table 39: fOSC_IN 8 MHz and tSU(HSE)
    /// 2 ms, typical.
    pub const TYPICAL: Hse = Hse { hz: 8_000_000, start_up: Time::from_ms(2) };

    /// A crystal of `hz` with the typical start-up time.
    pub const fn of(hz: u64) -> Hse {
        Hse { hz, start_up: Hse::TYPICAL.start_up }
    }

    /// Refuse a crystal outside what the datasheets allow: DS12232 rev 5
    /// and DS13867 rev 4, table 39, fOSC_IN 4 to 48 MHz.
    pub fn check(self) -> Result<(), String> {
        if (4_000_000..=48_000_000).contains(&self.hz) {
            Ok(())
        } else {
            Err(format!("an HSE crystal of {} Hz, outside 4 to 48 MHz", self.hz))
        }
    }

    /// The oscillator, off.
    pub fn oscillator(self) -> Oscillator {
        Oscillator::new(self.hz, self.start_up, 6)
    }
}

impl Default for Hse {
    fn default() -> Self {
        Hse::TYPICAL
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::oscillator::Requester;

    /// RM0444 rev 6 section 5.4.1, HSERDY: "Set by hardware to indicate that
    /// the HSE oscillator is stable", and "Once the HSEON bit is cleared,
    /// HSERDY goes low after 6 HSE clock cycles."
    #[test]
    fn hserdy_follows_the_start_up_time_and_drops_six_cycles_after_stopping() {
        let mut hse = Hse { hz: 8_000_000, start_up: Time::from_ms(1) }.oscillator();
        let us = Time::from_us;
        hse.request(Requester::Rcc, true, us(10));
        assert!(!hse.ready(Time::from_ns(1_009_999)));
        assert!(hse.ready(us(1_010)));
        hse.request(Requester::Rcc, false, us(2_000));
        let six = Time::from_ns(6 * 125);
        assert!(hse.ready(us(2_000) + six - Time::from_ps(1)));
        assert!(!hse.ready(us(2_000) + six));
    }

    /// DS12232 rev 5 table 39: fOSC_IN is 4 to 48 MHz.
    #[test]
    fn the_crystal_is_4_to_48_mhz() {
        assert_eq!(Hse::of(4_000_000).check(), Ok(()));
        assert_eq!(Hse::of(48_000_000).check(), Ok(()));
        let low = "an HSE crystal of 3999999 Hz, outside 4 to 48 MHz";
        assert_eq!(Hse::of(3_999_999).check(), Err(low.into()));
        let high = "an HSE crystal of 48000001 Hz, outside 4 to 48 MHz";
        assert_eq!(Hse::of(48_000_001).check(), Err(high.into()));
    }

    /// DS12232 rev 5 table 39: tSU(HSE) 2 ms, typical, for an 8 MHz crystal.
    #[test]
    fn the_typical_crystal_runs_at_8_mhz_after_2_ms() {
        let mut hse = Hse::TYPICAL.oscillator();
        hse.request(Requester::Rcc, true, Time::ZERO);
        let ready = Time::from_ms(2);
        assert_eq!(hse.edge(0), Some(ready));
        assert_eq!(hse.edge(8_000_000), Some(ready + Time::from_secs(1)));
    }
}
