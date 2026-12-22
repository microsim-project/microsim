//! Chips on boards with a 16 MHz crystal.

use microsim_avr::mega::{Config, Standalone};
use microsim_core::sim::Sim;
use microsim_core::sim::net::{Crystal, Element, NetId};
use microsim_core::units::Frequency;

/// A chip of `config`, with a 16 MHz crystal between its pins `xtal`.
pub fn on_16_mhz(config: Config, xtal: [&str; 2]) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    let ends = xtal.map(|pin| mcu.pin(pin).unwrap());
    place_16_mhz(&mut mcu.sim, ends);
    mcu
}

/// Place a 16 MHz crystal between two nets.
pub fn place_16_mhz(sim: &mut Sim, ends: [NetId; 2]) {
    let crystal = Crystal::new(Frequency::from_mhz(16));
    sim.build_component("Y1", None).add_element(Element::Crystal { ends, crystal });
}
