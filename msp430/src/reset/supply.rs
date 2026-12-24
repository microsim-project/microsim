//! What the reset logic sees of VCC: the brownout reset's thresholds and the
//! RAM's retention voltage.
//!
//! A level of VCC that nobody knows counts as high enough, as the core lets
//! the chip run then.

use microsim_core::peripheral::task::Cx;
use microsim_core::peripheral::{MemoryRequest, Reset};
use microsim_core::sim::net::{InputId, Level, NetId, Nets, Rails};
use microsim_core::sim::{Builder, Time};

use super::Logic;

/// The voltages of VCC that the reset logic goes by, in volts.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Levels {
    /// V(B_IT-), below which the brownout reset holds the chip.
    pub falling: f64,
    /// Vhys(B_IT-): VCC has to rise this far above V(B_IT-) for the chip to
    /// start.
    pub hysteresis: f64,
    /// V(RAMh), below which the RAM loses what it holds.
    pub retention: f64,
}

/// VCC against the levels, by comparators on it.
#[derive(Clone, Copy, Debug)]
pub struct Supply {
    /// Low while VCC is below V(B_IT-).
    falling: InputId,
    /// High while VCC is above V(B_IT-) + Vhys(B_IT-).
    rising: InputId,
    /// Low while VCC is below V(RAMh).
    retention: InputId,
    /// Where the RAM is.
    ram: u32,
}

impl Supply {
    /// The comparators of the chip that `sim` builds on `rails`, at `levels`,
    /// with its RAM at `ram`.
    pub fn new(sim: &mut Builder, rails: Rails, levels: Levels, ram: u32) -> Supply {
        let now = sim.now();
        let mut above = |volts: f64| sim.nets_mut().add_crossing(rails.vcc, rails.gnd, volts, now);
        Supply {
            falling: above(levels.falling),
            rising: above(levels.falling + levels.hysteresis),
            retention: above(levels.retention),
            ram,
        }
    }

    /// The net to wait on for a change of any comparator.
    fn net(self, cx: &Cx<Logic>) -> NetId {
        cx.nets(|nets, _| nets.input_net(self.falling))
    }

    /// Wait until VCC is above V(B_IT-) + Vhys(B_IT-), holding the chip in
    /// reset until then. When it rose, which may have been before.
    pub async fn rise(self, cx: &Cx<Logic>) -> Time {
        let net = self.net(cx);
        loop {
            let changed = cx.changed(net);
            let now = cx.now();
            let (rose, level) = cx.nets(|nets, clock| {
                let mut stretches = nets.reading_stretches(self.rising, clock.time_of_edge(now));
                stretches.next().expect("an input is always in a stretch")
            });
            if level != Level::Low {
                return rose;
            }
            // Resets the chip, and this with it, unless it is held already.
            cx.access(|_, bus| bus.hold_in_reset(Reset::PowerOn));
            changed.await;
        }
    }

    /// Reset the chip as VCC drops below V(B_IT-), which ends this, and have
    /// the RAM forget what it holds while VCC is below V(RAMh). A drop that
    /// was over by `since` is past.
    pub async fn watch(self, cx: &Cx<Logic>, mut since: Time) {
        let net = self.net(cx);
        loop {
            let changed = cx.changed(net);
            let now = cx.now();
            let (now, forget, dropped) = cx.nets(|nets, clock| {
                let now = clock.time_of_edge(now);
                let below = |input| below(nets, input, since, now);
                (now, below(self.retention), below(self.falling))
            });
            if forget {
                cx.access(|_, bus| bus.memory(MemoryRequest::PowerOff(self.ram)));
            }
            if dropped {
                cx.access(|_, bus| bus.hold_in_reset_again(Reset::PowerOn));
                return;
            }
            since = now;
            changed.await;
        }
    }
}

/// Whether `input` read low at `now`, or at any time after `since`.
fn below(nets: &Nets, input: InputId, since: Time, now: Time) -> bool {
    for (start, level) in nets.reading_stretches(input, now) {
        if level == Level::Low {
            return true;
        }
        if start <= since {
            return false;
        }
    }
    false
}
