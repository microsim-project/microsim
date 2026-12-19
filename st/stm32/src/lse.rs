//! The LSE, the low-speed external crystal oscillator of an STM32C0: RM0490
//! rev 6 section 6.2.4. It can clock the RTC.
//!
//! A 32.768 kHz crystal on OSCX_IN and OSCX_OUT, which a board may have:
//! [`crate::Config::lse`] says that it does. Its start-up time "can vary
//! significantly with the crystal manufacturer" (DS13867 rev 4 table 40 note
//! 3), so a test chooses it. [`Lse::TYPICAL`] has the datasheet's.
//!
//! RCC_CSR1's LSEON starts the oscillator, and LSERDY rises after its
//! start-up time. Its edges count from then. "After the LSEON bit is
//! cleared, LSERDY goes low after 6 external low-speed oscillator clock
//! cycles" (section 6.4.22). While it runs, it "takes control of its
//! associated pins and the GPIO configuration of these pins has no effect"
//! (section 8.3.13). The model gives the pins to the crystal whenever the
//! board has one.
// TODO: measure on hardware: the start-up time against LSERDY, and whether
// LSEDRV changes it. DS13867 rev 4 table 40 gives one typical tSU(LSE), 2 s,
// for either drive.

use microsim_core::sim::Time;

use crate::oscillator::Oscillator;

/// The LSE crystal on the board, as a test chooses it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lse {
    /// tSU(LSE), from LSEON to LSERDY.
    pub start_up: Time,
}

impl Lse {
    /// RM0490 rev 6 section 6.2.4: "The LSE crystal is a 32.768 kHz crystal
    /// or ceramic resonator." DS13867 rev 4 table 40 is for fLSE = 32.768
    /// kHz.
    pub const HZ: u64 = 32_768;

    /// DS13867 rev 4 table 40: tSU(LSE) 2 s, typical.
    pub const TYPICAL: Lse = Lse { start_up: Time::from_secs(2) };

    /// The oscillator, off.
    pub fn oscillator(self) -> Oscillator {
        Oscillator::new(Lse::HZ, self.start_up, 6)
    }
}

impl Default for Lse {
    fn default() -> Self {
        Lse::TYPICAL
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::oscillator::Requester;

    /// RM0490 rev 6 section 6.4.22, LSERDY: "Set and cleared by hardware to
    /// indicate when the external 32 kHz oscillator is ready (stable)", and
    /// "After the LSEON bit is cleared, LSERDY goes low after 6 external
    /// low-speed oscillator clock cycles."
    #[test]
    fn lserdy_follows_the_start_up_time_and_drops_six_cycles_after_stopping() {
        let mut lse = Lse { start_up: Time::from_ms(1) }.oscillator();
        let us = Time::from_us;
        lse.request(Requester::Rcc, true, us(10));
        assert!(!lse.ready(Time::from_ns(1_009_999)));
        assert!(lse.ready(us(1_010)));
        lse.request(Requester::Rcc, false, us(2_000));
        // A period is 30 517 578 ps, rounded down.
        let six = Time::from_ps(6 * 30_517_578);
        assert!(lse.ready(us(2_000) + six - Time::from_ps(1)));
        assert!(!lse.ready(us(2_000) + six));
    }

    /// DS13867 rev 4 table 40: 32.768 kHz.
    #[test]
    fn the_lse_runs_at_32768_hz() {
        let mut lse = Lse::TYPICAL.oscillator();
        lse.request(Requester::Rcc, true, Time::ZERO);
        let ready = Time::from_secs(2);
        assert_eq!(lse.edge(0), Some(ready));
        assert_eq!(lse.edge(32_768), Some(ready + Time::from_secs(1)));
    }
}
