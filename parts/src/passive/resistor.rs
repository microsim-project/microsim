//! A resistor between two nets.
//!
//! A resistor from one of its component's rails to another net pulls that
//! net towards the rail through its resistance, as a pull-up or a pull-down
//! does: the net is at the voltage of the divider it forms with whatever
//! else drives the net. One across the rails changes no voltage, as a
//! source holds them, and neither does one with both ends on one net.
//!
//! A resistor between two nets that are neither of its rails is part of a
//! network whose voltages only solving it gives, so it stops the run with
//! [`ComponentFault::Unmodelled`], and so does one on a component without
//! rails, as nothing says which end is a rail.

use microsim_core::ComponentFault;
use microsim_core::sim::Builder;
use microsim_core::sim::net::{Drive, Electrical, NetId};
use microsim_logic::package::Package;

/// Two pins, without supply pins.
pub const PACKAGE: Package = Package::passive(2);

/// Put a resistor of `ohms` between the nets `ends`. The component must be
/// on its rails before. It panics unless `ohms` is positive and finite.
pub fn add(sim: &mut Builder, ends: [NetId; 2], ohms: f64) {
    assert!(ohms > 0.0 && ohms.is_finite(), "a resistor of {ohms} Ω");
    let Some(rails) = sim.rails(sim.component()) else {
        return unmodelled(sim, "a resistor on a component without rails");
    };
    let [a, b] = ends;
    let other = |end| if end == a { b } else { a };
    let (net, drive) = if a == b || ends == [rails.vcc, rails.gnd] || ends == [rails.gnd, rails.vcc]
    {
        return;
    } else if ends.contains(&rails.vcc) {
        (other(rails.vcc), Drive::PullUp)
    } else if ends.contains(&rails.gnd) {
        (other(rails.gnd), Drive::PullDown)
    } else {
        return unmodelled(sim, "a resistor between two nets that are neither of its rails");
    };
    // The current a resistor may carry follows from its power rating, which
    // the netlist does not give.
    let electrical = Electrical {
        low: ohms,
        high: ohms,
        pull_down: ohms,
        pull_up: ohms,
        max_current: f64::INFINITY,
    };
    let driver = sim.add_driver(net, electrical);
    sim.drive(driver, drive);
}

/// Stop the run with `what` as soon as it starts.
fn unmodelled(sim: &mut Builder, what: &'static str) {
    sim.spawn(move |cx| async move { cx.fault(ComponentFault::Unmodelled { what }) });
}

#[cfg(test)]
mod tests;
