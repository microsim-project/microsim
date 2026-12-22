//! Helpers for the crate's tests.

use microsim_arm::mcu::Standalone;
use microsim_core::chip::oscillator::{Pins, add_crystal as crystal_with_load};
use microsim_core::sim::net::Crystal;
use microsim_core::sim::{Sim, Time};
use microsim_core::units::{Capacitance, Frequency};
use microsim_core::{Component, ComponentFault, Fault};

use crate::crystal::CrystalPins;
use crate::stm32c031::PART;

/// U1, the STM32C031 that `Standalone::new` builds for a test.
pub(crate) fn u1() -> Component {
    Component { reference: "U1".into(), value: Some(PART.into()) }
}

/// The fault `fault` in U1, the STM32C031 under test.
pub(crate) fn in_u1(fault: ComponentFault) -> Fault {
    Fault::Component { component: u1(), fault }
}

/// The load capacitors of the tests' crystals. DS12232 rev 5 and DS13867 rev 4,
/// section 5.3.7, recommend 5 to 20 pF.
pub(crate) const LOAD: Capacitance = Capacitance::from_pf(10);

/// Put Y1 between the pads `pads` of `mcu`: a crystal of `hz` that starts in
/// `start_up`, with its load capacitors.
pub(crate) fn place_crystal(mcu: &mut Standalone, pads: [&str; 2], hz: u64, start_up: Time) {
    let [input, output] = pads.map(|pad| mcu.pin(pad).unwrap());
    let pins = Pins { input, output, ground: mcu.rails.gnd };
    let crystal = Crystal { start_up: Some(start_up), ..Crystal::new(Frequency::from_hz(hz)) };
    crystal_with_load(&mut mcu.sim.build_component("Y1", None), pins, crystal, LOAD);
}

/// Put a crystal between the pins of an oscillator, as [`place_crystal`] does.
pub(crate) fn add_crystal(sim: &mut Sim, pins: Option<&CrystalPins>, hz: u64, start_up: Time) {
    let pins = pins.expect("the part has the pins").nets;
    let crystal = Crystal { start_up: Some(start_up), ..Crystal::new(Frequency::from_hz(hz)) };
    crystal_with_load(&mut sim.build_component("Y1", None), pins, crystal, LOAD);
}
