//! Chips on boards with a 16 MHz crystal.

use microsim_avr::mega::{Config, Standalone};
use microsim_core::chip::oscillator::{Pins, add_crystal};
use microsim_core::sim::Sim;
use microsim_core::sim::net::{Crystal, NetId};
use microsim_core::units::{Capacitance, Frequency};

/// A chip of `config`, with a 16 MHz crystal between its pins `xtal`.
pub fn on_16_mhz(config: Config, xtal: [&str; 2]) -> Standalone {
    let mut mcu = Standalone::new(config).unwrap();
    let ends = xtal.map(|pin| mcu.pad(pin).unwrap());
    let ground = mcu.rails.gnd;
    place_16_mhz(&mut mcu.sim, ends, ground);
    mcu
}

/// Place a 16 MHz crystal between two nets, with a load capacitor of 22 pF from
/// each to `ground`.
pub fn place_16_mhz(sim: &mut Sim, [input, output]: [NetId; 2], ground: NetId) {
    let crystal = Crystal::new(Frequency::from_mhz(16));
    let mut y1 = sim.build_component("Y1", None);
    add_crystal(&mut y1, Pins { input, output, ground }, crystal, Capacitance::from_pf(22));
}
