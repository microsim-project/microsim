//! The power-on reset and the brown-out detector, which watch the digital core
//! supply, DVDD: RP2040 datasheet sections 2.12.2 and 2.12.3, and RP2350
//! datasheet sections 7.6.1 and 7.6.2. What is quoted is the RP2040's.
//!
//! The detector "initiates a power-on reset cycle" once DVDD has been below its
//! threshold for tBOD.ASSERT. The chip is held in reset until DVDD has been
//! above DVDDTH.POR for tPOR.ASSERT. Later it may fall below that, if the
//! detector allows it.
//!
//! A brown-out of the RP2350 has a cause of its own, and lasts until DVDD has
//! been above DVDDTH.BOD.DEASSERT for tBOD.DEASSERT.
//!
//! BOD enables the detector and has its threshold. It needs no clock, so it
//! works in the DORMANT state too.
//!
//! A chip that is powered on with DVDD above DVDDTH.POR starts at once, without
//! tPOR.ASSERT. A DVDD whose voltage nobody knows counts as high enough, as it
//! does for the chip's supplies.

use std::task::Waker;

use microsim_core::param::Params;
use microsim_core::peripheral::{BusCx, Reset, WaitFor, WaitRequest};
use microsim_core::sim::net::{InputId, Level, NetId, Nets};
use microsim_core::sim::{self, Time};
use microsim_core::units::{Ratio, Voltage};
use microsim_desc::Chip;

use crate::Shared;

/// EN of BOD (RP2040 table 191, and RP2350 table 517).
pub(crate) const EN: u32 = 1 << 0;

/// What differs between the detectors of the two chips.
pub(crate) struct Variant {
    /// VSEL of BOD.
    pub vsel: u32,
    /// BOD after reset.
    pub reset: u32,
    /// The cause of a reset by the detector.
    pub cause: Reset,
    /// The symbols of DVDDTH.BOD, and of DVDDTH.BOD.DEASSERT and tBOD.DEASSERT
    /// if the detector has them.
    threshold: &'static str,
    release: Option<[&'static str; 2]>,
}

/// Table 191: 0.860 V.
#[cfg(feature = "rp2040")]
pub(crate) const RP2040: Variant = Variant {
    vsel: 0xF << 4,
    reset: 0x91,
    cause: Reset::PowerOn,
    threshold: "DVDDTH.BOD",
    release: None,
};

/// Table 517: 0.946 V by the reset value, as section 7.6.2.2 has it, where the
/// description of VSEL calls 0.860 V the default.
#[cfg(feature = "rp2350")]
pub(crate) const RP2350: Variant = Variant {
    vsel: 0x1F << 4,
    reset: 0xB1,
    cause: Reset::BrownOut,
    threshold: "DVDDTH.BOD.ASSERT",
    release: Some(["DVDDTH.BOD.DEASSERT", "tBOD.DEASSERT"]),
};

/// The numbers of the detector's waits among those of the block that polls it.
const LOOK_WAIT: u64 = 6;
const CLOCK_WAIT: u64 = 7;
const DVDD_WAIT: u64 = 8;

/// The parameters of the two blocks (RP2040 tables 194 and 195, and RP2350
/// tables 570 and 571).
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
    /// DVDDTH.BOD.DEASSERT, by the threshold selected, and tBOD.DEASSERT.
    pub release: Option<(Ratio, Time)>,
}

impl Limits {
    /// Those of the chip being built, which `chip` describes, with the chip's
    /// `params`.
    pub(crate) fn new(
        variant: &Variant,
        chip: &Chip,
        params: &Params,
        sim: &sim::Builder,
    ) -> Result<Limits, String> {
        let found = |symbol: &str| {
            let found = chip.parameters.iter().find(|parameter| parameter.symbol == symbol);
            found.ok_or_else(|| format!("its description needs a checked parameter {symbol}"))
        };
        let time = |symbol| found(symbol)?.time_in(params, sim, sim.component());
        let ratio = |symbol| found(symbol)?.ratio_in(params, sim, sim.component());
        let release = match variant.release {
            Some([threshold, delay]) => Some((ratio(threshold)?, time(delay)?)),
            None => None,
        };
        Ok(Limits {
            power_on: found("DVDDTH.POR")?.voltage_in(params, sim, sim.component())?,
            power_on_assert: time("tPOR.ASSERT")?,
            threshold: ratio(variant.threshold)?,
            active: time("tBOD.ACTIVE")?,
            assert: time("tBOD.ASSERT")?,
            enable: time("tBOD.ENABLE")?,
            program: time("tBOD.PROG")?,
            release,
        })
    }
}

/// What holds the chip in reset until DVDD has been high enough for a while:
/// the power-on reset block, or the detector after a brown-out.
#[derive(Clone, Copy)]
pub(crate) struct Hold {
    /// The cause of the reset that it ends.
    pub cause: Reset,
    pub dvdd: NetId,
    /// High while DVDD is high enough.
    reads: InputId,
    assert: Time,
}

impl Hold {
    /// Whether the chip's last reset is for it to end.
    pub(crate) fn is_of(&self, last: Option<Reset>) -> bool {
        last.unwrap_or(Reset::PowerOn) == self.cause
    }

    /// When the block ends the chip's last reset of its cause, if DVDD stays as
    /// it is. `None` while DVDD is too low.
    pub(crate) fn ends(&self, cx: &BusCx) -> Option<Time> {
        let (now, powered) = (cx.moment(), cx.powered_at());
        let begun = match cx.last_reset() {
            Some((cause, cycle)) if cause == self.cause => Some(cx.clock.time_of_edge(cycle)),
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
struct Seen {
    /// What it watches, if it is enabled.
    watch: Option<Watch>,
    /// It resets the chip.
    resets: bool,
    /// When it has to look again, if DVDD stays as it is.
    look_at: Option<Time>,
}

/// When the detector last looked at DVDD, and how long that holds.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Looked {
    /// The changes of DVDD and of the chip's clock up to then.
    changes: (u64, usize),
    /// When it has to look again, if nothing changes before.
    until: Option<Time>,
}

/// The brown-out detector.
#[derive(Clone)]
pub(crate) struct Detector {
    variant: &'static Variant,
    dvdd: NetId,
    /// What holds the chip in reset after power-on, and after a brown-out with
    /// a cause of its own.
    pub holds: Vec<Hold>,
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
    /// What it waits for, by [`LOOK_WAIT`] and the like.
    waits: [Option<WaitFor>; 3],
    /// Its last look, unless a register or a reset has changed it since.
    looked: Option<Looked>,
}

/// The voltage that `vsel` of BOD selects: 0.473 V, and 43 mV more for each
/// step (RP2040 table 191, and RP2350 table 517).
fn volts(vsel: u32) -> f64 {
    0.473 + 0.043 * f64::from(vsel >> 4)
}

impl Detector {
    /// The detector of a chip with DVDD on `dvdd`, as after power-on.
    pub(crate) fn new(
        variant: &'static Variant,
        sim: &mut sim::Builder,
        dvdd: NetId,
        gnd: NetId,
        limits: Limits,
    ) -> Self {
        let now = sim.now();
        let nets = sim.nets_mut();
        let reads = nets.crossing_add(dvdd, gnd, limits.power_on, now);
        let mut holds =
            vec![Hold { cause: Reset::PowerOn, dvdd, reads, assert: limits.power_on_assert }];
        if let Some((threshold, assert)) = limits.release {
            // The reset takes VSEL back.
            let above = volts(variant.reset & variant.vsel) * threshold.as_fraction();
            let reads =
                nets.crossing_add(dvdd, gnd, Voltage::from_uv((above * 1e6).round() as i64), now);
            holds.push(Hold { cause: variant.cause, dvdd, reads, assert });
        }
        Detector {
            variant,
            dvdd,
            holds,
            gnd,
            // Ground against itself never changes.
            reads: nets.crossing_add_movable(gnd, gnd, 1.0, now),
            limits,
            bod: variant.reset,
            vsel: variant.reset & variant.vsel,
            next: None,
            aimed: None,
            from: None,
            seen: now,
            waits: [None; 3],
            looked: None,
        }
    }

    pub(crate) fn read(&self) -> u32 {
        self.bod
    }

    /// Take a write of BOD. "Detection is disabled by writing a zero to the EN
    /// field", at once. Enabling it again takes tBOD.ENABLE, and another
    /// threshold tBOD.PROG.
    pub(crate) fn write(&mut self, value: u32, now: Time) {
        let (old, new) = (self.bod, value & (self.variant.vsel | EN));
        (self.bod, self.looked) = (new, None);
        if new & EN & !old != 0 {
            self.from = Some(now + self.limits.enable);
        }
        if old & new & EN == 0 {
            (self.vsel, self.next) = (new & self.variant.vsel, None);
        } else if (old ^ new) & self.variant.vsel != 0 {
            self.next = Some((now + self.limits.program, new & self.variant.vsel));
        }
    }

    /// BOD is reset with the chip after `cause`. That enables the detector,
    /// after a power-on reset or a brown-out with tBOD.ACTIVE, and else with
    /// tBOD.ENABLE.
    pub(crate) fn reset(&mut self, cause: Reset, now: Time) {
        let reset = self.variant.reset;
        (self.bod, self.vsel, self.next) = (reset, reset & self.variant.vsel, None);
        self.looked = None;
        let by_supply = matches!(cause, Reset::PowerOn | Reset::BrownOut);
        self.from = (!by_supply).then_some(now + self.limits.enable);
    }

    /// A reset of the chip has forgotten the waits.
    pub(crate) fn chip_reset(&mut self) {
        (self.waits, self.looked) = ([None; 3], None);
    }

    /// Have the detector look at DVDD, and reset the chip for it. `waker` has
    /// the chip poll the detector's block when it has to look again.
    pub(crate) fn follow(&mut self, waker: Option<&Waker>, cx: &mut BusCx) {
        // Its block is polled at every access to a register of the chip. To
        // look each time took 5 % of the time of a pin toggled by an RP2350.
        let changes = (cx.nets.changes(self.dvdd), cx.clock.changes());
        if let Some(looked) = self.looked
            && looked.changes == changes
            && looked.until.is_none_or(|until| cx.moment() < until)
        {
            return;
        }
        let seen = self.look(cx);
        if cx.shared::<Shared>().brown_out != seen.watch {
            cx.shared_mut::<Shared>().brown_out = seen.watch;
        }
        if seen.resets {
            cx.hold_in_reset_again(self.variant.cause);
        }
        let Some(waker) = waker else { return };
        let edge = seen.look_at.map(|at| WaitFor::Cycle(cx.clock.edge_at_or_after(at)));
        let on = [(LOOK_WAIT, edge), (CLOCK_WAIT, edge.map(|_| WaitFor::Clock))];
        let dvdd = (DVDD_WAIT, Some(WaitFor::Net(self.dvdd)));
        for ((number, on), before) in on.into_iter().chain([dvdd]).zip(&mut self.waits) {
            if let Some(before) = before.take() {
                cx.wait(WaitRequest::Cancel(number, before));
            }
            if let Some(on) = on {
                cx.wait(WaitRequest::Wait(number, on, waker.clone()));
            }
            *before = on;
        }
        self.looked = Some(Looked { changes, until: seen.look_at });
    }

    /// Look at DVDD, with the comparator at the threshold in effect.
    fn look(&mut self, cx: &mut BusCx) -> Seen {
        let now = cx.moment();
        if let Some((_, vsel)) = self.next.take_if(|(at, _)| *at <= now) {
            self.vsel = vsel;
        }
        if self.aimed != Some(self.vsel) {
            self.aimed = Some(self.vsel);
            let volts = volts(self.vsel) * self.limits.threshold.as_fraction();
            cx.crossing_aim(self.reads, self.dvdd, self.gnd, volts);
        }
        // DVDD may yet fall before the reset ends.
        let last = cx.last_reset().map(|(cause, _)| cause);
        let hold = self.holds.iter().find(|hold| hold.is_of(last));
        let ends = hold.filter(|_| self.from.is_none()).and_then(|hold| hold.ends(cx));
        if let Some(ends) = ends.filter(|&ends| ends <= now) {
            self.from = Some(ends + self.limits.active);
        }
        let watch = self.from.filter(|_| self.bod & EN != 0).map(|from| Watch {
            dvdd: self.dvdd,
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
