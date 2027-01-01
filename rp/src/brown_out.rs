//! The power-on reset and the brown-out detector, which watch the digital core
//! supply, DVDD: RP2040 datasheet sections 2.12.2 and 2.12.3.
//!
//! The detector "initiates a power-on reset cycle" once DVDD has been below its
//! threshold for tBOD.ASSERT. The chip is held in reset until DVDD has been
//! above DVDDTH.POR for tPOR.ASSERT. Later it may fall below that, if the
//! detector allows it.
//!
//! BOD enables the detector and has its threshold. It needs no clock, so it
//! works in the DORMANT state too.
//!
//! A chip that is powered on with DVDD above DVDDTH.POR starts at once, without
//! tPOR.ASSERT. A DVDD whose voltage nobody knows counts as high enough, as it
//! does for the chip's supplies.

use microsim_core::peripheral::{BusCx, Reset};
use microsim_core::sim::net::{InputId, Level, NetId, Nets};
use microsim_core::sim::{self, Time};
use microsim_core::units::{Ratio, Voltage};

/// EN and VSEL of BOD, and their values after reset (table 191).
pub(crate) const EN: u32 = 1 << 0;
const VSEL: u32 = 0xF << 4;
pub(crate) const WRITABLE: u32 = VSEL | EN;
pub(crate) const RESET: u32 = 0x91;

/// The parameters of the two blocks (tables 194 and 195).
#[derive(Clone, Copy)]
pub(crate) struct Limits {
    /// DVDDTH.POR.
    pub power_on: Voltage,
    /// tPOR.ASSERT.
    pub power_on_assert: Time,
    /// DVDDTH.BOD, by the threshold selected.
    pub threshold: Ratio,
    /// tBOD.ACTIVE, tBOD.ASSERT, tBOD.ENABLE and tBOD.PROG.
    pub active: Time,
    pub assert: Time,
    pub enable: Time,
    pub program: Time,
}

/// The power-on reset block.
#[derive(Clone, Copy)]
pub(crate) struct PowerOn {
    pub dvdd: NetId,
    /// High while DVDD is above DVDDTH.POR.
    reads: InputId,
    assert: Time,
}

impl PowerOn {
    /// When the block ends the chip's last power-on reset, if DVDD stays as it
    /// is. `None` while DVDD is too low.
    pub(crate) fn ends(&self, cx: &BusCx) -> Option<Time> {
        let (now, powered) = (cx.moment(), cx.powered_at());
        let begun = match cx.last_reset() {
            Some((Reset::PowerOn, cycle)) => Some(cx.clock.time_of_edge(cycle)),
            _ => None,
        };
        let from = begun.unwrap_or(powered);
        let (mut ends, mut until) = (None, None);
        for (start, level) in cx.nets.reading_stretches(self.reads, now) {
            let end = match begun {
                None if start <= powered => powered,
                _ => start.max(from) + self.assert,
            };
            // It may yet last long enough, or did before DVDD fell again.
            if level != Level::Low && until.is_none_or(|until| end <= until) {
                ends = Some(end);
            }
            if start <= from {
                break;
            }
            until = Some(start);
        }
        ends
    }
}

/// What the DORMANT state needs of the detector.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct Watch {
    pub dvdd: NetId,
    /// Low while DVDD is below the threshold.
    reads: InputId,
    /// When the detector became or becomes active.
    from: Time,
    assert: Time,
    /// A new threshold has yet to take effect.
    pub programming: bool,
}

impl Watch {
    /// When the detector resets the chip, if DVDD stays as it is at `now`, or
    /// when it should have since `seen`.
    pub(crate) fn resets_at(&self, nets: &Nets, seen: Time, now: Time) -> Option<Time> {
        let (mut resets, mut until) = (None, None);
        for (start, level) in nets.reading_stretches(self.reads, now) {
            let end = start.max(self.from) + self.assert;
            if level == Level::Low && until.is_none_or(|until| end <= until) {
                resets = Some(end);
            }
            if start <= self.from.max(seen) {
                break;
            }
            until = Some(start);
        }
        resets
    }
}

/// What the detector sees as it looks at DVDD.
pub(crate) struct Seen {
    /// What it watches, if it is enabled.
    pub watch: Option<Watch>,
    /// It resets the chip.
    pub resets: bool,
    /// When it has to look again, if DVDD stays as it is.
    pub look_at: Option<Time>,
}

/// The brown-out detector.
#[derive(Clone)]
pub(crate) struct Detector {
    pub power_on: PowerOn,
    gnd: NetId,
    reads: InputId,
    limits: Limits,
    /// The writable bits of BOD.
    bod: u32,
    /// The VSEL in effect, and the one to come, with when.
    vsel: u32,
    next: Option<(Time, u32)>,
    /// The VSEL that the comparator is set to.
    aimed: Option<u32>,
    /// When it became or becomes active. `None` until the power-on reset ends.
    from: Option<Time>,
    /// When it last looked at DVDD.
    seen: Time,
}

impl Detector {
    /// The detector of a chip with DVDD on `dvdd`, as after power-on.
    pub(crate) fn new(sim: &mut sim::Builder, dvdd: NetId, gnd: NetId, limits: Limits) -> Self {
        let now = sim.now();
        let nets = sim.nets_mut();
        let power_on = nets.crossing_add(dvdd, gnd, limits.power_on, now);
        Detector {
            power_on: PowerOn { dvdd, reads: power_on, assert: limits.power_on_assert },
            gnd,
            // Ground against itself never changes.
            reads: nets.crossing_add_movable(gnd, gnd, 1.0, now),
            limits,
            bod: RESET,
            vsel: RESET & VSEL,
            next: None,
            aimed: None,
            from: None,
            seen: now,
        }
    }

    pub(crate) fn read(&self) -> u32 {
        self.bod
    }

    /// Take a write of BOD. "Detection is disabled by writing a zero to the EN
    /// field", at once. Enabling it again takes tBOD.ENABLE, and another
    /// threshold tBOD.PROG.
    pub(crate) fn write(&mut self, value: u32, now: Time) {
        let (old, new) = (self.bod, value & WRITABLE);
        self.bod = new;
        if new & EN & !old != 0 {
            self.from = Some(now + self.limits.enable);
        }
        if old & new & EN == 0 {
            (self.vsel, self.next) = (new & VSEL, None);
        } else if (old ^ new) & VSEL != 0 {
            self.next = Some((now + self.limits.program, new & VSEL));
        }
    }

    /// BOD is reset with the chip after `cause`. That enables the detector,
    /// after a power-on reset with tBOD.ACTIVE, and else with tBOD.ENABLE.
    pub(crate) fn reset(&mut self, cause: Reset, now: Time) {
        (self.bod, self.vsel, self.next) = (RESET, RESET & VSEL, None);
        self.from = (cause != Reset::PowerOn).then_some(now + self.limits.enable);
    }

    /// The voltage that `vsel` selects: 0.473 V, and 43 mV more for each step
    /// (table 191), of which the chip has DVDDTH.BOD.
    fn volts(&self, vsel: u32) -> f64 {
        (0.473 + 0.043 * f64::from(vsel >> 4)) * self.limits.threshold.as_fraction()
    }

    /// Look at DVDD, with the comparator at the threshold in effect.
    pub(crate) fn look(&mut self, cx: &mut BusCx) -> Seen {
        let now = cx.moment();
        if let Some((_, vsel)) = self.next.take_if(|(at, _)| *at <= now) {
            self.vsel = vsel;
        }
        if self.aimed != Some(self.vsel) {
            self.aimed = Some(self.vsel);
            let volts = self.volts(self.vsel);
            cx.crossing_aim(self.reads, self.power_on.dvdd, self.gnd, volts);
        }
        // DVDD may yet fall before the power-on reset ends.
        let ends = if self.from.is_none() { self.power_on.ends(cx) } else { None };
        if let Some(ends) = ends.filter(|&ends| ends <= now) {
            self.from = Some(ends + self.limits.active);
        }
        let watch = self.from.filter(|_| self.bod & EN != 0).map(|from| Watch {
            dvdd: self.power_on.dvdd,
            reads: self.reads,
            from,
            assert: self.limits.assert,
            programming: self.next.is_some(),
        });
        let resets_at = watch.and_then(|watch| watch.resets_at(cx.nets, self.seen, now));
        self.seen = now;
        let programmed = self.next.map(|(at, _)| at);
        let look_at = [programmed, ends, resets_at].into_iter().flatten().filter(|&at| at > now);
        Seen { watch, resets: resets_at.is_some_and(|at| at <= now), look_at: look_at.min() }
    }
}

#[cfg(all(test, feature = "rp2040"))]
mod tests;
