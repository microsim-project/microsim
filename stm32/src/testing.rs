//! Helpers for the crate's tests.

use microsim_arm::mcu::Standalone;
use microsim_core::chip::oscillator::Pins;
use microsim_core::sim::net::{Crystal, Element};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::Frequency;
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

/// Put Y1 between the pads `pads` of `mcu`: a crystal of `hz` that starts in
/// `start_up`.
pub(crate) fn place_crystal(mcu: &mut Standalone, pads: [&str; 2], hz: u64, start_up: Time) {
    let ends = pads.map(|pad| mcu.pin(pad).unwrap());
    let crystal = Crystal { start_up: Some(start_up), ..Crystal::new(Frequency::from_hz(hz)) };
    mcu.sim.build_component("Y1", None).add_element(Element::Crystal { ends, crystal });
}

/// Put a crystal between the pins of an oscillator, as [`place_crystal`] does.
pub(crate) fn add_crystal(sim: &mut Sim, pins: Option<&CrystalPins>, hz: u64, start_up: Time) {
    let Pins { input, output, .. } = pins.expect("the part has the pins").nets;
    let crystal = Crystal { start_up: Some(start_up), ..Crystal::new(Frequency::from_hz(hz)) };
    let ends = [input, output];
    sim.build_component("Y1", None).add_element(Element::Crystal { ends, crystal });
}
