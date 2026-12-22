//! The brown-out detector, which resets the chip while VCC is too low.
//!
//! DS40002061B section 11.5, DS40002065A section 11.5, DS40002211A section
//! 12.2.3, Atmel-7766J section 8.5 and Atmel-7799E section 10.2.3: it compares
//! VCC with the level VBOT that BODLEVEL selects, with a hysteresis of VHYST
//! around it. DS40002211A has it watch AVCC, which the models have on VCC.
//!
//! "The BOD circuit will only detect a drop in VCC if the voltage stays below
//! the trigger level for longer than tBOD". The figures show the reset as VCC
//! falls below VBOT-. The model resets the chip once tBOD has passed, and a
//! shorter drop does nothing. The tables of the ATmega32U4 and the ATmega16U2
//! have no value for tBOD, and there every drop resets the chip at once.
//!
//! On the chips with BODS, that turns the detector off in sleep (DS40002061B
//! section 10.2): `system.rs` says when, through a net of the chip. The
//! detector is on again once the chip has woken, before the CPU runs, and a
//! drop that lasts until then resets the chip at once.
//!
//! A chip that powers on with VCC below VBOT+ has a brown-out reset after its
//! power-on reset, so it starts with both PORF and BORF set. The datasheets do
//! not say so in as many words. They have the chip reset while VCC is below
//! the level (section 11.2), BORF set by a brown-out reset, and only a power-on
//! reset clear it (section 11.9.1).
// TODO: measure on hardware which flags a slow rise of VCC sets, and tBOD.

use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::Reset;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{InputId, Level, NetId, Nets, Rails};
use microsim_core::sim::{Builder, Time, first};

use super::Logic;

/// What the brown-out detector goes by.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Levels {
    /// VBOT, the level that BODLEVEL selects, in volts.
    pub vbot: f64,
    /// VHYST, in volts.
    pub hysteresis: f64,
    /// tBOD, for how long VCC has to be too low to reset the chip.
    pub shortest_drop: Time,
}

/// The comparators that watch VCC.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Detector {
    /// Low while VCC is below VBOT-, VBOT - VHYST/2.
    falling: InputId,
    /// High while VCC is above VBOT+, VBOT + VHYST/2.
    rising: InputId,
    shortest_drop: Time,
    /// High while BODS has the detector off.
    off: NetId,
}

/// What VCC has done.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Supply {
    /// It is high enough.
    Up,
    /// It is too low, and resets the chip if it is so until this.
    Low { until: Time },
    /// It was too low for long enough to reset the chip.
    Dropped,
    /// Nobody knows its voltage.
    Unknown,
}

impl Detector {
    /// The detector of the chip that `sim` builds, which is off while the net
    /// `off` is high.
    pub(crate) fn new(sim: &mut Builder, levels: Levels, off: NetId) -> Detector {
        let Rails { vcc, gnd } = sim.rails(sim.component()).expect("the chip has rails");
        let now = sim.now();
        let Levels { vbot, hysteresis, shortest_drop } = levels;
        let mut above = |volts| sim.nets_mut().add_crossing(vcc, gnd, volts, now);
        Detector {
            falling: above(vbot - hysteresis / 2.0),
            rising: above(vbot + hysteresis / 2.0),
            shortest_drop,
            off,
        }
    }

    /// Whether VCC is not yet above VBOT+.
    pub(super) fn is_low(self, cx: &Cx<Logic>) -> bool {
        let level = cx.nets(|nets, _| nets.reading(self.rising));
        if !matches!(level, Level::High | Level::Low) {
            unknown(cx);
        }
        level == Level::Low
    }

    /// Wait until VCC is above VBOT+ after a brown-out reset at cycle `reset`.
    /// When it rose.
    pub(super) async fn recovery(self, cx: &Cx<Logic>, reset: u64) -> Time {
        let net = cx.nets(|nets, _| nets.input_net(self.rising));
        loop {
            let changed = cx.changed(net);
            let now = cx.now();
            let rose = cx.nets(|nets, clock| {
                let (reset, now) = (clock.time_of_edge(reset), clock.time_of_edge(now));
                let mut rose = None;
                for (start, level) in nets.reading_stretches(self.rising, now) {
                    if level == Level::High {
                        rose = Some(start);
                    }
                    if start <= reset {
                        break;
                    }
                }
                rose
            });
            if let Some(rose) = rose {
                return rose;
            }
            // Faults if nobody knows the voltage.
            self.is_low(cx);
            changed.await;
        }
    }

    /// What VCC has done at `now`, but for the drops that were over by `since`.
    fn supply(self, nets: &Nets, since: Time, now: Time) -> Supply {
        let mut stretches = nets.reading_stretches(self.falling, now);
        let (mut end, level) = stretches.next().expect("an input is always in a stretch");
        let until = end + self.shortest_drop;
        if level == Level::Low && until <= now {
            return Supply::Dropped;
        }
        while end > since {
            let Some((start, level)) = stretches.next() else { break };
            if level == Level::Low && end - start > self.shortest_drop {
                return Supply::Dropped;
            }
            end = start;
        }
        match level {
            Level::High => Supply::Up,
            Level::Low => Supply::Low { until },
            Level::Floating | Level::Unknown | Level::Conflict => Supply::Unknown,
        }
    }

    /// Reset the chip as VCC drops below VBOT-, which ends this. A drop that
    /// was over by `since` is past.
    pub(super) async fn watch(self, cx: &Cx<Logic>, since: Time) {
        let net = cx.nets(|nets, _| nets.input_net(self.falling));
        // The reset that started this may have hidden a drop since the cycle
        // before.
        let before = cx.now().saturating_sub(1);
        let mut since = since.max(cx.nets(|_, clock| clock.time_of_edge(before)));
        loop {
            let changed = cx.changed(net);
            let now = cx.now();
            let switched = cx.changed(self.off);
            let (time, off, supply) = cx.nets(|nets, clock| {
                let now = clock.time_of_edge(now);
                let off = nets.level(self.off) == Level::High;
                (now, off, self.supply(nets, since, now))
            });
            since = time;
            if off {
                switched.await;
                // What VCC did meanwhile is past.
                let now = cx.now();
                since = cx.nets(|_, clock| clock.time_of_edge(now));
                continue;
            }
            match supply {
                Supply::Dropped => {
                    cx.access(|_, bus| bus.hold_in_reset_again(Reset::BrownOut));
                    return;
                }
                Supply::Low { until } => {
                    let until = cx.nets(|_, clock| clock.edge_at_or_after(until));
                    first([cx.until(until), changed, switched]).await;
                }
                Supply::Up => _ = first([changed, switched]).await,
                Supply::Unknown => {
                    unknown(cx);
                    first([changed, switched]).await;
                }
            }
        }
    }
}

/// Nobody knows VCC's voltage, so the detector cannot tell what it does.
fn unknown(cx: &Cx<Logic>) {
    cx.fault(PeripheralFault::Unmodelled {
        what: "the brown-out detector with no voltage known for VCC",
    });
}

#[cfg(test)]
mod tests;
