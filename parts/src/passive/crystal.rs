//! A crystal or a ceramic resonator between two nets.
//!
//! It is passive, so it drives nothing. An oscillator that runs from it finds
//! it with [`crystal_circuit`](microsim_core::chip::oscillator::crystal_circuit).
//! The levels of its nets are not modelled: a model that reads one stops the
//! run with [`Unsolved`](microsim_core::ComponentFault::Unsolved), which names
//! the crystal. No logic level is there to read on hardware either, but a
//! small sine wave.

use microsim_core::sim::Builder;
use microsim_core::sim::net::{Crystal, Element, NetId};
use microsim_logic::package::Package;

/// Two pins, without supply pins, as an HC-49 has.
pub const PACKAGE: Package = Package::passive(2);

/// Put `crystal` between the nets `ends`. It panics if its frequency is zero.
pub fn add(sim: &mut Builder, ends: [NetId; 2], crystal: Crystal) {
    sim.add_element(Element::Crystal { ends, crystal });
}

#[cfg(test)]
mod tests;
