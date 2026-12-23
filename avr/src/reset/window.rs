//! VCC against two thresholds, one for its fall and one for its rise.

use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{InputId, Level, NetId, Nets, Rails};
use microsim_core::sim::{Builder, Time};

use super::Logic;

/// The comparators of a detector that watches VCC.
#[derive(Clone, Copy, Debug)]
pub(super) struct Window {
    /// Low while VCC is below the threshold for its fall.
    falling: InputId,
    /// High while VCC is above the threshold for its rise.
    rising: InputId,
    /// For how long VCC has to be too low to count.
    shortest_drop: Time,
}

/// What VCC has done.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Supply {
    /// It is high enough.
    Up,
    /// It is too low, and has dropped if it is so until this.
    Low { until: Time },
    /// It was too low for long enough.
    Dropped,
    /// Nobody knows its voltage.
    Unknown,
}

impl Window {
    /// The comparators of the chip that `sim` builds, for a VCC that falls
    /// below `falling` volts for `shortest_drop`, and rises above `rising`.
    pub fn new(sim: &mut Builder, falling: f64, rising: f64, shortest_drop: Time) -> Window {
        let Rails { vcc, gnd } = sim.rails(sim.component()).expect("the chip has rails");
        let now = sim.now();
        let mut above = |volts| sim.nets_mut().add_crossing(vcc, gnd, volts, now);
        Window { falling: above(falling), rising: above(rising), shortest_drop }
    }

    /// The net to wait on for a change of either comparator.
    pub fn net(self, cx: &Cx<Logic>) -> NetId {
        cx.nets(|nets, _| nets.input_net(self.falling))
    }

    /// High if VCC is above the threshold for its rise, low if it is not, or
    /// else a level that says nobody knows.
    pub fn risen(self, cx: &Cx<Logic>) -> Level {
        cx.nets(|nets, _| nets.reading(self.rising))
    }

    /// Wait until VCC is not below the threshold for its rise, from `since` on.
    /// When it rose, which may have been before.
    pub async fn rise(self, cx: &Cx<Logic>, since: Time) -> Time {
        let net = self.net(cx);
        loop {
            let changed = cx.changed(net);
            let now = cx.now();
            let rose = cx.nets(|nets, clock| {
                let mut rose = None;
                for (start, level) in nets.reading_stretches(self.rising, clock.time_of_edge(now)) {
                    if level != Level::Low {
                        rose = Some(start);
                    }
                    if start <= since {
                        break;
                    }
                }
                rose
            });
            if let Some(rose) = rose {
                return rose;
            }
            changed.await;
        }
    }

    /// What VCC has done at `now`, but for the drops that were over by `since`.
    pub fn supply(self, nets: &Nets, since: Time, now: Time) -> Supply {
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
}
