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
//! A VCC whose voltage nobody knows is a finding of its own, and high enough
//! here.
//!
//! "The Power-on Reset will not work unless the supply voltage has been below
//! VPOT (falling)" (notes of the tables): a chip added to a simulation, and one
//! whose supply was at 0 V, has been.

use microsim_core::peripheral::Reset;
use microsim_core::peripheral::task::Cx;
use microsim_core::sim::net::Level;
use microsim_core::sim::{Builder, Time};

use super::Logic;
use super::window::{Supply, Window};

/// The power-on reset's detector.
#[derive(Clone, Copy, Debug)]
pub(crate) struct PowerOn(Window);

impl PowerOn {
    /// The detector of the chip that `sim` builds, with VPOT at `falling` and
    /// `rising` volts.
    ///
    /// The ranges of the two overlap, and each is chosen by itself. A chip has
    /// the lower one for the fall, so it is no higher than the other here.
    pub(crate) fn new(sim: &mut Builder, falling: f64, rising: f64) -> PowerOn {
        PowerOn(Window::new(sim, falling.min(rising), rising, Time::ZERO))
    }

    /// After a power-on reset that began at `began`, keep the chip in it until
    /// VCC is above VPOT. When it rose.
    pub(super) async fn rise(self, cx: &Cx<Logic>, began: Time) -> Time {
        if self.0.risen(cx) == Level::Low {
            // Resets the chip, and this with it, unless it is held already.
            cx.access(|_, bus| bus.hold_in_reset(Reset::PowerOn));
        }
        self.0.rise(cx, began).await
    }

    /// Reset the chip as VCC drops below VPOT, which ends this. A drop that was
    /// over by `since` is past.
    pub(super) async fn watch(self, cx: &Cx<Logic>, mut since: Time) {
        let net = self.0.net(cx);
        loop {
            let changed = cx.changed(net);
            let now = cx.now();
            let (time, supply) = cx.nets(|nets, clock| {
                let now = clock.time_of_edge(now);
                (now, self.0.supply(nets, since, now))
            });
            if supply == Supply::Dropped {
                cx.access(|_, bus| bus.hold_in_reset_again(Reset::PowerOn));
                return;
            }
            since = time;
            changed.await;
        }
    }
}

#[cfg(all(test, feature = "classic"))]
mod tests;
