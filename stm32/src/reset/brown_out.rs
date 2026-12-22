//! The brown-out reset, for a chip whose option bytes switch it on: a reset as
//! at power-on that lasts while VCC is too low.

use std::ops::Bound;

use microsim_core::fault::PeripheralFault;
use microsim_core::peripheral::Reset;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{InputId, Level, Rails};
use microsim_core::sim::{self, Time};
use microsim_core::units::Voltage;

use super::Logic;

/// The voltages of VCC that the brown-out reset goes by.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Thresholds {
    /// The chip leaves the reset above this.
    pub rising: Voltage,
    /// The chip is reset below this.
    pub falling: Voltage,
}

/// The comparator that watches VCC.
#[derive(Clone, Copy)]
pub(super) struct Detector {
    crossing: InputId,
    rails: Rails,
}

impl Detector {
    /// The detector of the chip being built, which compares nothing yet.
    pub(super) fn new(sim: &mut sim::Builder) -> Detector {
        let rails = sim.rails(sim.component()).expect("a chip with reset logic has rails");
        let now = sim.now();
        // Ground against itself never changes.
        let crossing = sim.nets_mut().add_movable_crossing(rails.gnd, rails.gnd, 1.0, now);
        Detector { crossing, rails }
    }

    /// Whether VCC is above `volts`. A VCC without a known voltage is a fault.
    fn is_above(self, cx: &Cx<Logic>, volts: Voltage) -> bool {
        let Rails { vcc, gnd, .. } = self.rails;
        let level = cx.nets(|nets, _| nets.crossing(vcc, gnd, volts.as_volts()));
        if !matches!(level, Level::High | Level::Low) {
            cx.fault(PeripheralFault::Unmodelled {
                what: "the brown-out reset with no voltage known for VCC",
            });
        }
        level != Level::Low
    }

    /// Wait until VCC is above `volts`, or else below, which it may be already.
    async fn wait(self, cx: &Cx<Logic>, volts: Voltage, above: bool) {
        let Rails { vcc, gnd, .. } = self.rails;
        let time = || {
            let now = cx.now();
            cx.nets(|_, clock| clock.time_of_edge(now))
        };
        let mut since = time();
        cx.access(|_, bus| bus.aim_crossing(self.crossing, vcc, gnd, volts));
        let wanted = if above { Level::High } else { Level::Low };
        loop {
            let changed = cx.changed(vcc);
            if self.is_above(cx, volts) == above {
                return;
            }
            let now = time();
            // It may have been there and back since the last poll.
            let range = (Bound::Excluded(since), Bound::Included(now));
            let was = cx.nets(|nets, _| {
                nets.reading_changes_in(self.crossing, range).any(|change| change.to == wanted)
            });
            if was {
                return;
            }
            since = now;
            changed.await;
        }
    }

    /// After a power reset, keep the chip in it until VCC is above the
    /// threshold. When the reset began to end: then, or as VCC rose.
    pub(super) async fn power_on(self, cx: &Cx<Logic>, levels: Thresholds) -> Time {
        let began = match cx.last_reset() {
            Some((Reset::PowerOn, at)) => cx.nets(|_, clock| clock.time_of_edge(at)),
            _ => Time::ZERO,
        };
        let powered = cx.powered_at().max(began);
        if self.is_above(cx, levels.rising) {
            return powered;
        }
        // Holding the chip resets it, and this model with it, which then
        // finds it held already.
        cx.access(|_, bus| bus.hold_in_reset(Reset::PowerOn));
        self.wait(cx, levels.rising, true).await;
        let now = cx.now();
        cx.nets(|_, clock| clock.time_of_edge(now))
    }

    /// Reset the chip as VCC falls below the threshold, which ends this.
    pub(super) async fn watch(self, cx: &Cx<Logic>, levels: Thresholds) {
        let loads = matches!(cx.last_reset(), Some((Reset::OptionBytes, _)));
        if loads && self.is_above(cx, levels.falling) && !self.is_above(cx, levels.rising) {
            cx.fault(PeripheralFault::Undefined {
                what: "the brown-out reset loaded with VCC between its two thresholds",
            });
        }
        self.wait(cx, levels.falling, false).await;
        cx.access(|_, bus| bus.hold_in_reset_again(Reset::PowerOn));
    }
}
