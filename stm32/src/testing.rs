//! Helpers for the crate's tests.

use microsim_core::chip::oscillator::{Pins, crystal_add as crystal_with_load};
use microsim_core::chip::{self, Core};
use microsim_core::sim::net::Crystal;
#[cfg(feature = "stm32u5")]
use microsim_core::sim::{Builder, net::NetId};
use microsim_core::sim::{Sim, Time};
use microsim_core::units::{Capacitance, Frequency};
#[cfg(feature = "stm32c0")]
use microsim_core::{Component, ComponentFault, Fault};

use crate::crystal::CrystalPins;
#[cfg(feature = "stm32c0")]
use crate::stm32c031::PART;

/// U1, the STM32C031 that `Standalone::new` builds for a test.
#[cfg(feature = "stm32c0")]
pub(crate) fn u1() -> Component {
    Component { reference: "U1".into(), value: Some(PART.into()) }
}

/// The fault `fault` in U1, the STM32C031 under test.
#[cfg(feature = "stm32c0")]
pub(crate) fn in_u1(fault: ComponentFault) -> Fault {
    Fault::Component { component: u1(), fault }
}

/// The load capacitors of the tests' crystals. DS12232 rev 5 and DS13867 rev 4,
/// section 5.3.7, recommend 5 to 20 pF.
pub(crate) const LOAD: Capacitance = Capacitance::from_pf(10);

/// Put Y1 between the pads `pads` of `mcu`: a crystal of `hz` that starts in
/// `start_up`, with its load capacitors.
pub(crate) fn crystal_place<C: Core>(
    mcu: &mut chip::Standalone<C>,
    pads: [&str; 2],
    hz: u64,
    start_up: Time,
) {
    let [input, output] = pads.map(|pad| mcu.pad(pad).unwrap());
    let pins = Pins { input, output, ground: mcu.rails.gnd };
    let crystal = Crystal { start_up: Some(start_up), ..Crystal::new(Frequency::from_hz(hz)) };
    crystal_with_load(&mut mcu.sim.component_build("Y1", None), pins, crystal, LOAD);
}

/// Put a crystal between the pins of an oscillator, as [`crystal_place`] does.
pub(crate) fn crystal_add(sim: &mut Sim, pins: Option<&CrystalPins>, hz: u64, start_up: Time) {
    let pins = pins.expect("the part has the pins").nets;
    let crystal = Crystal { start_up: Some(start_up), ..Crystal::new(Frequency::from_hz(hz)) };
    crystal_with_load(&mut sim.component_build("Y1", None), pins, crystal, LOAD);
}

/// The instructions WFI and WFE. DDI 0419E sections A6.7.76 and A6.7.75.
pub(crate) const WFI: u16 = 0xBF30;
pub(crate) const WFE: u16 = 0xBF20;

/// The firmware `elf` with other instructions: of each pair, the first is in it
/// once and becomes the second.
pub(crate) fn patched(elf: &[u8], instructions: &[(u16, u16)]) -> Vec<u8> {
    let mut elf = elf.to_vec();
    for &(from, to) in instructions {
        let (halves, _) = elf.as_chunks_mut::<2>();
        let mut halves = halves.iter_mut().filter(|half| **half == from.to_le_bytes());
        let half = halves.next().expect("the firmware has the instruction");
        assert!(halves.next().is_none(), "{from:#06x} is in the firmware twice");
        *half = to.to_le_bytes();
    }
    elf
}

/// Have `part` panic if the level of `net` lasts for no time at all, which the
/// history of the net does not show, though other parts see it.
#[cfg(feature = "stm32u5")]
pub(crate) fn spurs_refuse(mut part: Builder<'_>, net: NetId) {
    part.spawn(move |cx| async move {
        let (mut was, mut since) = (cx.level(net), None);
        loop {
            cx.changed(net).await;
            let (level, now) = (cx.level(net), Some(cx.now()));
            if level != was {
                assert_ne!(now, since, "a spur");
                (was, since) = (level, now);
            }
        }
    });
}

/// The STM32F3 or STM32F4 of `config`, with BOOT0 on ground, as on a board that
/// boots from the main flash.
#[cfg(any(feature = "stm32f3", feature = "stm32f4"))]
pub(crate) fn boot0_low(
    config: crate::Config,
) -> Result<microsim_arm::v7m::Standalone, chip::BuildError> {
    microsim_arm::v7m::Standalone::wired(config, |_, rails, chip| chip.pad("BOOT0", rails.gnd))
}
