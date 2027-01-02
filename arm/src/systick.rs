//! SysTick, the system timer of the ARMv6-M and ARMv7-M architectures.
//!
//! Sources: ARMv6-M Architecture Reference Manual (DDI 0419E) section B3.3,
//! and ARMv7-M Architecture Reference Manual (DDI 0403E.e) section B3.3,
//! which define it the same way.
//
// SysTick lives in the core rather than as a peripheral on the chip's bus:
// its counter is plain arithmetic on the core's cycle count, and reaching
// zero sets a bit in ICSR, which belongs to the core.

use std::sync::Arc;

use microsim_core::chip::DomainCount;

/// Register offsets from the System Control Space's base.
pub(crate) mod reg {
    pub const SYST_CSR: u32 = 0x010;
    pub const SYST_RVR: u32 = 0x014;
    pub const SYST_CVR: u32 = 0x018;
    pub const SYST_CALIB: u32 = 0x01C;
}

/// The system timer: a 24-bit counter that counts down to zero and
/// reloads.
///
/// Its value is computed from the tick count since the last register
/// write, so it needs no work per cycle.
///
/// It counts from `anchor` in cycles of its own: see [`SysTick::own`]. They are
/// the core's, or the edges of a reference clock that the chip gives it.
#[derive(Clone, Debug)]
pub(crate) struct SysTick {
    enable: bool,
    tickint: bool,
    /// Count the core clock rather than the reference clock.
    core_clock: bool,
    reload: u32,
    /// The counter value at cycle `anchor`.
    value: u32,
    anchor: u64,
    countflag: bool,
    /// Zero crossings up to this cycle have been counted.
    synced: u64,
    /// The chip has a reference clock that has no model.
    unmodelled: bool,
    /// The reference clock as a divider of the core clock, if the chip
    /// has one.
    // TODO: on hardware, check how the reference clock's edges line up
    // with the core clock's. The model assumes every `divider`-th cycle,
    // counting from power-on.
    divider: Option<u32>,
    /// The core cycle at which its clocks stopped, while they are.
    stopped_at: Option<u64>,
    /// The core cycles for which its clocks were stopped before that, which
    /// it does not count. Its other cycles are less these.
    stopped_for: u64,
    /// What SYST_CALIB reads as.
    calib: u32,
    /// The reference clock, if it is not a fraction of the core's.
    reference: Option<Reference>,
}

/// A reference clock of its own, such as an oscillator of the chip's.
#[derive(Clone, Debug)]
struct Reference {
    count: Arc<DomainCount>,
    /// The edges that it has had while SysTick's clocks were stopped, which
    /// SysTick does not count.
    missed: u64,
    /// The counter does not reach zero before this core cycle, so that there is
    /// nothing to look at until then. That is for each instruction, and the
    /// edges of a clock take a while to work out.
    quiet_until: u64,
}

impl SysTick {
    /// A disabled SysTick. `divider` is the reference clock as a divider of
    /// the core clock, if the chip has one, and SYST_CALIB reads as
    /// `calib`.
    pub(crate) fn new(divider: Option<u32>, calib: u32) -> SysTick {
        SysTick {
            enable: false,
            tickint: false,
            core_clock: divider.is_none(),
            reload: 0,
            value: 0,
            anchor: 0,
            countflag: false,
            synced: 0,
            unmodelled: false,
            divider,
            stopped_at: None,
            stopped_for: 0,
            calib,
            reference: None,
        }
    }

    /// Have the reference clock be `count`, which has the same edges as the one
    /// before up to the cycle that the core has reached.
    #[cfg(feature = "armv8m")]
    pub(crate) fn reference_set(&mut self, count: Arc<DomainCount>) {
        let missed = self.reference.as_ref().map_or(0, |reference| reference.missed);
        self.reference = Some(Reference { count, missed, quiet_until: 0 });
    }

    /// Whether it is to count a reference clock that does not run.
    #[cfg(feature = "armv8m")]
    pub(crate) fn has_no_clock(&self) -> bool {
        self.enable && self.on_reference().is_some_and(|reference| !reference.count.runs())
    }

    /// The reference clock, if it counts that and it is not a fraction of the
    /// core's.
    fn on_reference(&self) -> Option<&Reference> {
        self.reference.as_ref().filter(|_| !self.core_clock)
    }

    /// As [`SysTick::new`], of a chip whose reference clock has no model:
    /// SysTick can choose it, but not count it.
    #[cfg(feature = "armv8m")]
    pub(crate) fn without_model(calib: u32) -> SysTick {
        SysTick { core_clock: false, unmodelled: true, ..SysTick::new(None, calib) }
    }

    /// Whether it is to count a clock that has no model.
    #[cfg(feature = "armv8m")]
    pub(crate) fn is_stuck(&self) -> bool {
        self.enable && !self.core_clock && self.unmodelled && self.reference.is_none()
    }

    /// Stop its clocks at `cycle`, after [`SysTick::pends`]: it holds its
    /// count until [`SysTick::start`].
    pub(crate) fn stop(&mut self, cycle: u64) {
        self.stopped_at = Some(cycle);
    }

    /// Start its clocks again at `cycle`.
    pub(crate) fn start(&mut self, cycle: u64) {
        if let Some(stopped) = self.stopped_at.take() {
            self.stopped_for += cycle - stopped;
            if let Some(reference) = &mut self.reference {
                reference.missed += reference.count.at(cycle) - reference.count.at(stopped);
                reference.quiet_until = 0;
            }
        }
    }

    /// The cycle that it counts at the core's cycle `cycle`.
    fn own(&self, cycle: u64) -> u64 {
        let cycle = self.stopped_at.map_or(cycle, |stopped| stopped.min(cycle));
        match self.on_reference() {
            Some(reference) => reference.count.at(cycle) - reference.missed,
            None => cycle - self.stopped_for,
        }
    }

    /// The core's cycle at which it has counted to its own `cycle`. `None` if
    /// its clock has stopped before.
    fn core_cycle(&self, cycle: u64) -> Option<u64> {
        match self.on_reference() {
            Some(reference) => reference.count.cycle_of(cycle + reference.missed),
            None => Some(cycle + self.stopped_for),
        }
    }

    /// Bring SysTick up to `cycle`. Returns whether it reached zero with
    /// TICKINT set, which pends the SysTick exception.
    pub(crate) fn pends(&mut self, cycle: u64) -> bool {
        if self.on_reference().is_none() {
            return self.sync(self.own(cycle)) && self.tickint;
        }
        self.reference_pends(cycle)
    }

    /// As [`SysTick::pends`], on a reference clock that is not a fraction of
    /// the core's.
    #[cold]
    fn reference_pends(&mut self, cycle: u64) -> bool {
        if self.on_reference().is_some_and(|reference| cycle < reference.quiet_until) {
            return false;
        }
        let crossed = self.sync(self.own(cycle));
        let next = self.next_crossing_cycle().and_then(|next| self.core_cycle(next));
        if let Some(reference) = &mut self.reference {
            reference.quiet_until = next.unwrap_or(u64::MAX);
        }
        crossed && self.tickint
    }

    /// The next cycle at which SysTick will pend its exception, for a core
    /// that sleeps until then. None while its clocks are stopped.
    pub(crate) fn next_event(&self) -> Option<u64> {
        if !self.tickint || self.stopped_at.is_some() {
            return None;
        }
        self.core_cycle(self.next_crossing_cycle()?)
    }

    /// Read the register at `offset` at `cycle`, after [`SysTick::pends`].
    /// `None` if it is not one of SysTick's.
    pub(crate) fn read(&mut self, offset: u32, cycle: u64) -> Option<u32> {
        let cycle = self.own(cycle);
        Some(match offset {
            reg::SYST_CSR => {
                let value = u32::from(self.enable)
                    | u32::from(self.tickint) << 1
                    | u32::from(self.core_clock) << 2
                    | u32::from(self.countflag) << 16;
                self.countflag = false;
                value
            }
            reg::SYST_RVR => self.reload,
            reg::SYST_CVR => self.value_at(cycle),
            reg::SYST_CALIB => self.calib,
            _ => return None,
        })
    }

    /// Write the register at `offset` at `cycle`, after [`SysTick::pends`].
    /// `false` if it is not one of SysTick's.
    pub(crate) fn write(&mut self, offset: u32, value: u32, cycle: u64) -> bool {
        let (core, cycle) = (cycle, self.own(cycle));
        if let Some(reference) = &mut self.reference {
            reference.quiet_until = 0;
        }
        match offset {
            reg::SYST_CSR => {
                self.reanchor(cycle);
                self.enable = value & 1 != 0;
                self.tickint = value & 2 != 0;
                // Without a reference clock, CLKSOURCE reads as one.
                let has_reference =
                    self.divider.is_some() || self.unmodelled || self.reference.is_some();
                self.core_clock = value & 4 != 0 || !has_reference;
                // Its cycles may be those of another clock now.
                let cycle = self.own(core);
                (self.anchor, self.synced) = (cycle, cycle);
            }
            reg::SYST_RVR => {
                self.reanchor(cycle);
                self.reload = value & 0x00FF_FFFF;
            }
            reg::SYST_CVR => {
                // Any write clears the counter and COUNTFLAG, without an
                // exception.
                self.reanchor(cycle);
                self.value = 0;
                self.countflag = false;
            }
            // SYST_CALIB is read-only.
            reg::SYST_CALIB => {}
            _ => return false,
        }
        true
    }

    /// Clock ticks in the cycles `(from, to]`.
    fn ticks(&self, from: u64, to: u64) -> u64 {
        match (self.core_clock, self.divider) {
            (false, Some(d)) => to / u64::from(d) - from / u64::from(d),
            _ => to - from,
        }
    }

    /// The cycle of the `t`-th tick after the anchor.
    fn cycle_of_tick(&self, t: u64) -> u64 {
        match (self.core_clock, self.divider) {
            (false, Some(d)) => (self.anchor / u64::from(d) + t) * u64::from(d),
            _ => self.anchor + t,
        }
    }

    /// The counter `t` ticks after the anchor. At zero, the next tick
    /// reloads; the tick after the reload counts down.
    fn value_after(&self, t: u64) -> u32 {
        let (v, r) = (u64::from(self.value), u64::from(self.reload));
        if t <= v { (v - t) as u32 } else { (r - (t - v - 1) % (r + 1)) as u32 }
    }

    /// How many times the counter has gone from 1 to 0 in the first `t`
    /// ticks after the anchor.
    fn crossings(&self, t: u64) -> u64 {
        let (v, r) = (u64::from(self.value), u64::from(self.reload));
        let first = u64::from(v >= 1 && t >= v);
        let later = if r >= 1 && t > v { (t - v) / (r + 1) } else { 0 };
        first + later
    }

    /// The tick after `t` at which the counter next goes from 1 to 0.
    fn next_crossing(&self, t: u64) -> Option<u64> {
        let (v, r) = (u64::from(self.value), u64::from(self.reload));
        if v >= 1 && t < v {
            Some(v)
        } else if r >= 1 {
            Some(v + ((t.max(v) - v) / (r + 1) + 1) * (r + 1))
        } else {
            None
        }
    }

    fn value_at(&self, cycle: u64) -> u32 {
        if self.enable { self.value_after(self.ticks(self.anchor, cycle)) } else { self.value }
    }

    /// Count the zero crossings up to `cycle`. Returns whether there were
    /// any.
    fn sync(&mut self, cycle: u64) -> bool {
        let crossed = self.enable
            && self.crossings(self.ticks(self.anchor, cycle))
                > self.crossings(self.ticks(self.anchor, self.synced));
        self.countflag |= crossed;
        self.synced = self.synced.max(cycle);
        crossed
    }

    /// Start counting afresh from the value at `cycle`, before a change.
    fn reanchor(&mut self, cycle: u64) {
        self.value = self.value_at(cycle);
        (self.anchor, self.synced) = (cycle, cycle);
    }

    /// The cycle at which the counter next goes from 1 to 0.
    fn next_crossing_cycle(&self) -> Option<u64> {
        if !self.enable {
            return None;
        }
        let t = self.next_crossing(self.ticks(self.anchor, self.synced))?;
        Some(self.cycle_of_tick(t))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn systick(value: u32, reload: u32) -> SysTick {
        SysTick {
            enable: true,
            tickint: true,
            core_clock: true,
            reload,
            value,
            anchor: 0,
            countflag: false,
            synced: 0,
            unmodelled: false,
            divider: None,
            stopped_at: None,
            stopped_for: 0,
            calib: 0,
            reference: None,
        }
    }

    /// The counter tick by tick, as B3.3.1 "SysTick operation"
    /// describes it: at zero, the next tick reloads; otherwise it counts
    /// down, and going from 1 to 0 is the event.
    fn naive(value: u32, reload: u32, ticks: u64) -> (Vec<u32>, Vec<u64>) {
        let (mut v, mut values, mut crossings) = (value, vec![value], vec![]);
        for t in 1..=ticks {
            if v == 0 {
                v = reload;
            } else {
                v -= 1;
                if v == 0 {
                    crossings.push(t);
                }
            }
            values.push(v);
        }
        (values, crossings)
    }

    /// SysTick's closed-form arithmetic gives the same values and zero
    /// crossings as counting tick by tick.
    #[test]
    fn systick_arithmetic_matches_counting_tick_by_tick() {
        for value in 0..6 {
            for reload in 0..6 {
                let st = systick(value, reload);
                let (values, crossings) = naive(value, reload, 40);
                for t in 0..=40u64 {
                    assert_eq!(
                        st.value_after(t),
                        values[t as usize],
                        "value {value} reload {reload} tick {t}"
                    );
                    let expected = crossings.iter().filter(|&&c| c <= t).count() as u64;
                    assert_eq!(st.crossings(t), expected, "value {value} reload {reload} tick {t}");
                    let next = crossings.iter().copied().find(|&c| c > t);
                    if t < 30 {
                        assert_eq!(
                            st.next_crossing(t),
                            next,
                            "value {value} reload {reload} tick {t}"
                        );
                    }
                }
            }
        }
    }

    /// On the reference clock, SysTick counts once every divider cycles.
    ///
    /// DDI 0419E section B3.3.3: CLKSOURCE = 0 selects the external reference
    /// clock.
    #[test]
    fn the_reference_clock_ticks_every_divider_cycles() {
        let mut st = systick(3, 9);
        st.core_clock = false;
        st.divider = Some(8);
        st.anchor = 5;
        // Ticks at cycles 8, 16 and 24: the counter is 0 from cycle 24.
        assert_eq!(st.value_at(23), 1);
        assert_eq!(st.value_at(24), 0);
        assert_eq!(st.next_crossing_cycle(), Some(24));
    }

    /// While its clocks are stopped, SysTick holds its count and has no event,
    /// and then counts on from there. On the reference clock, the divider holds
    /// where it was too.
    #[test]
    fn a_stopped_systick_counts_on_from_where_it_was() {
        for divider in [None, Some(8)] {
            let mut running = systick(5, 9);
            running.core_clock = divider.is_none();
            running.divider = divider;
            let mut stopped = running.clone();
            assert!(!stopped.pends(3));
            stopped.stop(3);
            assert!(!stopped.pends(1000), "{divider:?}");
            assert_eq!(stopped.next_event(), None, "{divider:?}");
            stopped.start(1003);
            assert_eq!(stopped.next_event(), running.next_event().map(|at| at + 1000));
            for cycle in 3..200 {
                let pends = running.pends(cycle);
                assert_eq!(stopped.pends(cycle + 1000), pends, "{divider:?} at {cycle}");
                let count = running.read(reg::SYST_CVR, cycle);
                assert_eq!(stopped.read(reg::SYST_CVR, cycle + 1000), count);
            }
        }
    }

    /// A core clock of 10 MHz, and a reference of 1 MHz whose first edge is at
    /// 1 us, that stops after its edge `last`.
    #[cfg(feature = "armv8m")]
    fn reference(last: Option<u64>) -> Arc<DomainCount> {
        use microsim_core::sim::{Clock, Time};
        let mut domain = Clock::starting(1_000_000, Time::from_us(1));
        if let Some(last) = last {
            domain.stop(last);
        }
        Arc::new(DomainCount::new(Clock::new(10_000_000), domain))
    }

    /// On a reference of its own, SysTick counts at the edges of that, and may
    /// change over to the core's clock and back.
    ///
    /// DDI 0553B.z section D1.2.241: CLKSOURCE = 0 selects the external clock.
    #[cfg(feature = "armv8m")]
    #[test]
    fn a_reference_of_its_own_ticks_at_its_own_edges() {
        let mut st = SysTick::new(None, 0);
        st.reference_set(reference(None));
        st.write(reg::SYST_RVR, 2, 0);
        st.write(reg::SYST_CSR, 3, 0);
        // 2 from the edge at cycle 10, 1 from 20 and 0 from 30.
        assert_eq!(st.next_event(), Some(30));
        assert!(!st.pends(29));
        assert_eq!(st.read(reg::SYST_CVR, 29), Some(1));
        assert!(st.pends(30));
        assert!(!st.pends(31));
        assert_eq!(st.next_event(), Some(60));
        assert!(!st.pends(45));
        // On the core's clock, two cycles to zero.
        st.write(reg::SYST_CSR, 7, 45);
        assert_eq!(st.next_event(), Some(47));
        assert!(st.pends(47));
        st.write(reg::SYST_CSR, 3, 47);
        assert_eq!(st.read(reg::SYST_CVR, 49), Some(0));
        assert_eq!(st.next_event(), Some(70));
    }

    /// While its clocks are stopped, as in deep sleep, it misses the edges of
    /// its reference. A reference that has stopped brings no event.
    #[cfg(feature = "armv8m")]
    #[test]
    fn a_stopped_systick_misses_the_edges_of_its_reference() {
        let mut st = SysTick::new(None, 0);
        st.reference_set(reference(None));
        st.write(reg::SYST_RVR, 9, 0);
        st.write(reg::SYST_CSR, 3, 0);
        assert!(!st.pends(35));
        st.stop(35);
        assert!(!st.pends(500));
        assert_eq!((st.read(reg::SYST_CVR, 500), st.next_event()), (Some(7), None));
        st.start(505);
        assert_eq!((st.read(reg::SYST_CVR, 505), st.next_event()), (Some(7), Some(570)));
        st.reference_set(reference(Some(55)));
        assert_eq!(st.next_event(), None);
        assert!(!st.pends(1000) && st.has_no_clock());
        assert_eq!(st.read(reg::SYST_CVR, 1000), Some(1));
    }
}
