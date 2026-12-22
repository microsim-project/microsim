//! A capacitor between two nets.
//!
//! One across a supply changes no voltage, as a source holds it. What one
//! does on any other net is not modelled: a model that reads such a net stops
//! the run with [`Unsolved`](microsim_core::ComponentFault::Unsolved), which
//! names the capacitor.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Element, NetId};
use microsim_core::units::Capacitance;
use microsim_logic::package::Package;

/// Two pins, without supply pins.
pub const PACKAGE: Package = Package::passive(2);

/// Put a capacitor of `capacitance` between the nets `ends`, the positive one
/// first if it is polarised. It panics if `capacitance` is zero.
pub fn add(sim: &mut Builder, ends: [NetId; 2], capacitance: Capacitance) {
    sim.add_element(Element::Capacitor { ends, capacitance });
}

#[cfg(test)]
mod tests;
