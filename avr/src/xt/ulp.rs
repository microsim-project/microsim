//! The 32.768 kHz ultra low power oscillator as the watchdog and the RTC count
//! it: DS40002204A section 10.3.4.1.2.
//!
//! It goes on in every sleep mode while one of them uses it, whatever the main
//! clock does. So both are on the chip's clock and work out the oscillator's
//! edges.
//!
//! Its edges are counted from power-on, as if it ran all the time. Not settled:
//! how long after the first of its users asks for it it starts, for which table
//! 36-13 has 250 us.
// TODO: measure on an ATtiny1614 how much longer the first period of the
// watchdog and the RTC takes.

use microsim_core::peripheral::BusCx;
use microsim_core::sim::{Clock, Time};

/// The oscillator divided by a power of two.
#[derive(Clone, Debug)]
pub struct Ulp {
    /// Its time zero is power-on.
    clock: Clock,
    divider: u64,
}

impl Ulp {
    /// The oscillator of `hz` divided by `divider`.
    pub fn new(hz: u64, divider: u64) -> Ulp {
        Ulp { clock: Clock::new(hz), divider }
    }

    /// The same oscillator divided by `divider`.
    pub fn divided(&self, divider: u64) -> Ulp {
        Ulp { clock: self.clock.clone(), divider }
    }

    /// The number of the last edge at or before the cycle being processed.
    pub fn edge(&self, cx: &BusCx) -> u64 {
        let since_power_on = cx.clock.time_of_edge(cx.cycle) - cx.powered_at();
        let next = self.clock.edge_at_or_after(since_power_on + Time::from_ps(1));
        (next - 1) / self.divider
    }

    /// The first cycle of the chip at which the edge `edge` is over.
    pub fn cycle_of(&self, edge: u64, cx: &BusCx) -> u64 {
        let since_power_on = self.clock.time_of_edge(edge * self.divider);
        cx.clock.edge_at_or_after(cx.powered_at() + since_power_on)
    }
}
