//! A resistor between two nets.
//!
//! A resistor from one of its component's rails to another net pulls that
//! net towards the rail through its resistance, as a pull-up or a pull-down
//! does: the net is at the voltage of the divider it forms with whatever
//! else drives the net. One across the rails changes no voltage, as a
//! source holds them, and neither does one with both ends on one net.
//!
//! A resistor between two nets that are neither of its rails is part of a
//! network that is not solved, and so is one on a component without rails. A
//! model that reads such a net stops the run with
//! [`Unsolved`](microsim_core::ComponentFault::Unsolved), which names the
//! resistor.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Element, NetId};
use microsim_core::units::Resistance;
use microsim_logic::package::Package;

/// Two pins, without supply pins.
pub const PACKAGE: Package = Package::passive(2);

/// Put a resistor of `resistance` between the nets `ends`. Its component must
/// be on its rails before. It panics if `resistance` is zero.
pub fn add(sim: &mut Builder, ends: [NetId; 2], resistance: Resistance) {
    sim.add_element(Element::Resistor { ends, resistance });
}

#[cfg(test)]
mod tests;
