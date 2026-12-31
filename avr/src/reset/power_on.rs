//! The power-on reset, which holds the chip while VCC is below VPOT.
//!
//! DS40002061B section 11.3, DS40002065A section 11.3, DS40002211A section
//! 12.2.1, Atmel-7766J section 8.3 and Atmel-7799E section 10.2.1: "Reaching
//! the Power-on Reset threshold voltage invokes the delay counter, which
//! determines how long the device is kept in RESET after VCC rise. The RESET
//! signal is activated again, without any delay, when VCC decreases below the
//! detection level." VPOT has a value for the rise and a lower one for the
//! fall.
//!
//! The datasheets do not say what SRAM and the registers hold after a drop
//! below VPOT that does not reach 0 V. The model has them keep what they held.
//!
//! On the ATtiny4, 5, 9 and 10 the VCC level monitor resets the chip too, with
//! a "regular Power-On Reset" below the level it has selected. It "will keep
//! the device in reset as long as VCC is below the reset level", and then the
//! start-up time follows (DS40002060A section 9.2.2). The reset clears VLMCSR,
//! so that the monitor is off from there on: the reset logic remembers the
//! level until VCC is above it, or falls below VPOT, where the power-on reset
//! proper has the chip.
// TODO: measure on an ATtiny10 that the chip is not let go with VLMCSR clear.
//!
//! A VCC whose voltage nobody knows is a finding of its own, and high enough
//! here.
//!
//! "The Power-on Reset will not work unless the supply voltage has been below
//! VPOT (falling)" (notes of the tables): a chip added to a simulation, and one
//! whose supply was at 0 V, has been.

use microsim_core::peripheral::Reset;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::{Level, NetId};
use microsim_core::sim::{Builder, Time, first};

use super::window::{Supply, Window};
use super::{Logic, Part};

/// The power-on reset's detector.
#[derive(Clone, Copy, Debug)]
pub(crate) struct PowerOn {
    vpot: Window,
    /// Those of the VCC level monitor.
    monitor: Option<[Monitor; 2]>,
}

/// A level of the VCC level monitor that resets the chip.
#[derive(Clone, Copy, Debug)]
struct Monitor {
    /// High while the monitor compares VCC with it.
    on: NetId,
    level: Window,
}

impl PowerOn {
    /// The detector of the chip that `sim` builds, with VPOT at `falling` and
    /// `rising` volts.
    ///
    /// The ranges of the two overlap, and each is chosen by itself. A chip has
    /// the lower one for the fall, so it is no higher than the other here.
    pub(crate) fn new(sim: &mut Builder, falling: f64, rising: f64) -> PowerOn {
        let vpot = Window::new(sim, falling.min(rising), rising, Time::ZERO);
        PowerOn { vpot, monitor: None }
    }

    /// The detector of a chip whose VCC level monitor resets it below one of
    /// two levels, in volts, each while its net is high.
    pub(crate) fn with_monitor(self, sim: &mut Builder, levels: [(NetId, f64); 2]) -> PowerOn {
        let mut monitor =
            |(on, volts)| Monitor { on, level: Window::new(sim, volts, volts, Time::ZERO) };
        PowerOn { monitor: Some(levels.map(&mut monitor)), ..self }
    }

    /// After a power-on reset that began at `began`, keep the chip in it until
    /// VCC is above VPOT, and above the level of the VCC level monitor if that
    /// reset it. When it rose.
    pub(super) async fn rise(self, cx: &Cx<Logic>, began: Time) -> Time {
        if self.vpot.risen(cx) == Level::Low {
            // Resets the chip, and this with it, unless it is held already.
            cx.access(|_, bus| bus.hold_in_reset(Reset::PowerOn));
        }
        let rose = self.vpot.rise(cx, began).await;
        let Some(level) = cx.regs(|logic| logic.held_below) else { return rose };
        let parts: [Part<'_>; 2] = [
            // A drop below VPOT resets the chip again, and this with it.
            Box::pin(async {
                self.watch(cx, rose.max(began)).await;
                std::future::pending::<()>().await;
            }),
            Box::pin(async { _ = level.rise(cx, began).await }),
        ];
        first(parts).await;
        cx.access(|logic, _| logic.held_below = None);
        level.rise(cx, began).await.max(began)
    }

    /// Reset the chip as VCC drops below a level that its VCC level monitor
    /// compares it with, which ends this.
    pub(super) async fn monitor(self, cx: &Cx<Logic>) {
        let Some(monitor) = self.monitor else { return std::future::pending().await };
        let vcc = self.vpot.net(cx);
        loop {
            let changed = [vcc, monitor[0].on, monitor[1].on].map(|net| cx.changed(net));
            let now = cx.now();
            let dropped = cx.nets(|nets, clock| {
                let now = clock.time_of_edge(now);
                monitor.into_iter().find(|monitor| {
                    nets.level(monitor.on) == Level::High
                        && monitor.level.supply(nets, now, now) == Supply::Dropped
                })
            });
            if let Some(Monitor { level, .. }) = dropped {
                cx.access(|logic, bus| {
                    logic.held_below = Some(level);
                    bus.hold_in_reset_again(Reset::PowerOn);
                });
                return;
            }
            first(changed).await;
        }
    }

    /// Reset the chip as VCC drops below VPOT, which ends this. A drop that was
    /// over by `since` is past.
    pub(super) async fn watch(self, cx: &Cx<Logic>, mut since: Time) {
        let net = self.vpot.net(cx);
        loop {
            let changed = cx.changed(net);
            let now = cx.now();
            let (time, supply) = cx.nets(|nets, clock| {
                let now = clock.time_of_edge(now);
                (now, self.vpot.supply(nets, since, now))
            });
            if supply == Supply::Dropped {
                cx.access(|logic, bus| {
                    logic.held_below = None;
                    bus.hold_in_reset_again(Reset::PowerOn);
                });
                return;
            }
            since = time;
            changed.await;
        }
    }
}

#[cfg(all(test, feature = "classic"))]
mod tests;
