//! A resistor between two nets.
//!
//! A resistor from one of its component's rails to another net pulls that
//! net towards the rail through its resistance, as a pull-up or a pull-down
//! does: the net is at the voltage of the divider it forms with whatever
//! else drives the net. One across the rails changes no voltage, as a
//! source holds them, and neither does one with both ends on one net.
//!
//! A resistor between any other nets connects them: a signal behind it follows
//! what drives the other end, and what loads it. The nets solve all that such
//! resistors connect together. A resistor on a component without rails is one
//! of these, whatever it is on.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Element, NetId};
use microsim_core::units::Resistance;
use microsim_logic::package::Package;

/// Two pins, without supply pins.
pub const PACKAGE: Package = Package::passive(2);

/// Put a resistor of `resistance` between the nets `ends`. It panics if
/// `resistance` is zero.
pub fn add(sim: &mut Builder, ends: [NetId; 2], resistance: Resistance) {
    sim.add_element(Element::Resistor { ends, resistance });
}

#[cfg(test)]
mod tests;
