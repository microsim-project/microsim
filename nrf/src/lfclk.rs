//! LFCLK, the 32.768 kHz clock, as the peripherals that run from it see it.
//!
//! CLOCK starts and stops it, and the watchdog has the LFRC run as long as no
//! other source does (4413_417 v1.11 section 6.36). Its rising edges are
//! numbered from 1 on, through all the times that it ran, so that a peripheral
//! can tell what it does at an edge that may not come soon.
//!
//! The first rising edge comes a period after the clock started, with a falling
//! edge between. The change from the LFRC to the LFXO, once that runs, leaves
//! the edges as they were. So does LFCLKSTOP while the watchdog runs, though
//! the LFRC may have to start then on the chip.

use microsim_core::peripheral::{BusCx, Signal};
use microsim_core::sim::Time;

use crate::Shared;
use crate::interface::WAKE;

/// A period has 15625/8 cycles of the 64 MHz clock.
const PERIOD: u64 = 15625;
const PARTS: u64 = 8;

/// tSTART_LFRC (section 5.4.4.4).
pub(crate) const LFRC_START: Time = Time::from_us(1000);

#[derive(Clone, Default)]
pub(crate) struct Lfclk {
    /// The rising edges up to when it last stopped.
    before: u64,
    /// The cycle from which it runs, if it is started.
    from: Option<u64>,
    /// The cycles from which CLOCK has it run, and from which the watchdog
    /// does.
    clock: Option<u64>,
    watchdog: Option<u64>,
    /// The addresses of the peripherals that run from it.
    pub users: Vec<u32>,
}

impl Lfclk {
    pub fn is_running(&self, cycle: u64) -> bool {
        self.from.is_some_and(|from| from <= cycle)
    }

    /// The latest rising edge by `cycle`.
    pub fn edge_at(&self, cycle: u64) -> u64 {
        let ran = self.from.map_or(0, |from| cycle.saturating_sub(from));
        self.before + ran * PARTS / PERIOD
    }

    /// The cycle of the rising edge `edge`, one after the clock last started,
    /// if the clock is started.
    pub fn cycle_of(&self, edge: u64) -> Option<u64> {
        Some(self.from? + ((edge - self.before) * PERIOD).div_ceil(PARTS))
    }

    /// The first rising edge after the first falling edge at or after `cycle`.
    pub fn edge_after_falling(&self, cycle: u64) -> u64 {
        let ran = self.from.map_or(0, |from| cycle.saturating_sub(from));
        // The falling edges before `cycle`. Edge n is at n and a half periods,
        // in the cycle that this rounds up to.
        let falling = (2 * PARTS * ran.saturating_sub(1) + PERIOD) / (2 * PERIOD);
        self.before + falling + 1
    }

    /// It after a reset that only the watchdog survives.
    pub fn after_reset(mut self) -> Lfclk {
        self.clock = None;
        self
    }

    /// Have it run as CLOCK and the watchdog say.
    fn update(&mut self, now: u64) {
        let from = self.clock.into_iter().chain(self.watchdog).min();
        if from.is_some() && self.is_running(now) {
            return;
        }
        self.before = self.edge_at(now);
        self.from = from;
    }

    /// Have it run from the cycle `from` on for CLOCK, or no longer.
    fn set(&mut self, from: Option<u64>, now: u64) {
        self.clock = from;
        self.update(now);
    }
}

/// Have the LFCLK run from the cycle `from` on, or stop now, and tell the
/// peripherals that run from it.
pub(crate) fn lfclk_set(bus: &mut BusCx, from: Option<u64>) {
    lfclk_change(bus, |lfclk, now| lfclk.set(from, now));
}

/// Have the LFCLK run for the watchdog, from the LFRC if nothing else has
/// started it.
pub(crate) fn lfclk_force(bus: &mut BusCx) {
    let started = bus.clock.edge_at_or_after(bus.time() + LFRC_START);
    lfclk_change(bus, |lfclk, now| {
        let from = if lfclk.is_running(now) { now } else { started };
        lfclk.watchdog = Some(from);
        lfclk.update(now);
    });
}

fn lfclk_change(bus: &mut BusCx, change: impl FnOnce(&mut Lfclk, u64)) {
    let now = bus.cycle;
    let lfclk = &mut bus.shared_mut::<Shared>().lfclk;
    change(lfclk, now);
    for user in lfclk.users.clone() {
        bus.peripheral_signal(user, Signal { number: WAKE, data: [user, 0] });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 64 MHz divided by 32.768 kHz is 1953.125.
    #[test]
    fn eight_periods_are_15625_cycles() {
        let mut clock = Lfclk::default();
        clock.set(Some(1000), 10);
        let cycles = [1, 2, 8, 16].map(|edge| clock.cycle_of(edge));
        assert_eq!(cycles, [2954, 4907, 16_625, 32_250].map(Some));
        for edge in 1..100 {
            let cycle = clock.cycle_of(edge).unwrap();
            assert_eq!([clock.edge_at(cycle - 1), clock.edge_at(cycle)], [edge - 1, edge]);
        }
    }

    #[test]
    fn the_edges_count_on_after_the_clock_was_stopped() {
        let mut clock = Lfclk::default();
        clock.set(Some(0), 0);
        clock.set(None, 5000);
        assert_eq!([clock.edge_at(5000), clock.edge_at(50_000)], [2, 2]);
        assert_eq!(clock.cycle_of(3), None);
        clock.set(Some(100_000), 90_000);
        assert_eq!(clock.edge_at(99_999), 2);
        assert_eq!(clock.cycle_of(3), Some(101_954));
    }

    /// Falling edges are at 977, 2930 and 4883.
    #[test]
    fn a_rising_edge_after_a_falling_one_is_half_a_period_to_one_and_a_half_away() {
        let mut clock = Lfclk::default();
        clock.set(Some(0), 0);
        let cycles = [0, 977, 978, 1954, 2930, 2931];
        assert_eq!(cycles.map(|cycle| clock.edge_after_falling(cycle)), [1, 1, 2, 2, 2, 3]);
    }

    #[test]
    fn a_clock_that_does_not_run_yet_has_its_first_edges_to_come() {
        let mut clock = Lfclk::default();
        assert_eq!(clock.edge_after_falling(700), 1);
        clock.set(Some(1000), 10);
        assert_eq!(clock.edge_after_falling(700), 1);
        assert!(!clock.is_running(999));
        assert!(clock.is_running(1000));
    }
}
