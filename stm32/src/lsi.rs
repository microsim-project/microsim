//! The LSI, the low-speed internal RC oscillator of an STM32C0: RM0490 rev 6
//! section 6.2.5. It clocks the independent watchdog.
//!
//! Its frequency and start-up time differ from chip to chip and with voltage
//! and temperature. They are parameters of the chip's description, by the
//! datasheet's symbols: fLSI, and tSU(LSI) or tsu(LSI), as
//! [`crate::Family::lsi_start_up`] has it.
//!
//! The oscillator runs while RCC_CSR2's LSION asks for it, or the
//! independent watchdog does, which forces it on once started (section
//! 6.2.12). It is ready after its start-up time, and its edges count from
//! then. After it is switched off, LSIRDY "goes low after 3 LSI oscillator
//! clock cycles" (section 6.4.23).
// TODO: measure on hardware: the start-up time, which DS13867 rev 4 table 42
// gives as 80 µs typical and 130 µs at most, against LSIRDY.

use microsim_core::ComponentId;
use microsim_core::param::Params;
use microsim_core::sim::{Sim, Time};

use crate::Description;
use crate::oscillator::Oscillator;

/// The LSI of one chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lsi {
    pub hz: u64,
    /// From switching it on to LSIRDY.
    pub start_up: Time,
}

impl Lsi {
    /// The LSI of a `device`, the component `component` of `sim`, as `params`
    /// choose its parameters, or why its description does not give them.
    pub(crate) fn of(
        device: &Description,
        params: &Params,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<Lsi, String> {
        let hz = params
            .value("fLSI", &device.lsi_frequency, sim, component)
            .map_err(|error| format!("parameter fLSI: {error}"))?
            .as_hz();
        let symbol = device.family.lsi_start_up;
        let start_up = params
            .value(symbol, &device.lsi_start_up, sim, component)
            .map_err(|error| format!("parameter {symbol}: {error}"))?;
        Ok(Lsi { hz, start_up })
    }

    /// The oscillator, off. LSIRDY "goes low after 3 LSI oscillator clock
    /// cycles" (RM0490 rev 6 section 6.4.23).
    pub fn oscillator(self) -> Oscillator {
        Oscillator::new(self.hz, self.start_up, 3)
    }
}

/// The STM32C031's typical LSI, for tests of a peripheral on its own: DS13867
/// rev 4 table 42.
#[cfg(test)]
pub(crate) const TEST: Lsi = Lsi { hz: 32_000, start_up: Time::from_us(80) };

#[cfg(test)]
mod tests {
    use super::*;
    use crate::oscillator::Requester;

    /// RM0490 rev 6 section 6.4.23: LSIRDY is set once the oscillator is
    /// stable, and "After the LSION bit is cleared, LSIRDY goes low after 3
    /// LSI oscillator clock cycles."
    #[test]
    fn lsirdy_follows_the_start_up_time_and_drops_three_cycles_after_stopping() {
        let mut lsi = TEST.oscillator();
        let us = Time::from_us;
        lsi.request(Requester::Rcc, true, us(10));
        assert!(!lsi.ready(us(89)));
        assert!(lsi.ready(us(90)));
        lsi.request(Requester::Rcc, false, us(200));
        assert!(lsi.ready(us(200) + Time::from_ns(93_749)));
        assert!(!lsi.ready(us(200) + Time::from_ns(93_750)));
    }
}
