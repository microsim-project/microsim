//! The output of the on-chip voltage regulator, which supplies the core on
//! most boards.

use std::collections::BTreeMap;

use microsim_core::chip::SupplyPin;
use microsim_core::sim;
use microsim_core::sim::net::{Drive, DriverId, Electrical, NetId, Rails};

/// The output voltage after reset, in volts (RP2040 datasheet section 2.10.3,
/// and RP2350 datasheet f6dffdf503a8 section 6.3).
const VOLTS: f64 = 1.1;

/// The electrical characteristics of the output.
// TODO: the values from the datasheets.
const OUTPUT: Electrical = Electrical::PLACEHOLDER;

/// The net on the board of the supply `name`, of a chip with the supply pins
/// `supplies` of which `wired` are on nets.
pub(crate) fn supply_net(
    supplies: &[SupplyPin],
    wired: &BTreeMap<String, NetId>,
    name: &str,
) -> Option<NetId> {
    let pin = supplies.iter().find(|supply| supply.name == name)?;
    wired.get(&pin.pin).copied()
}

/// Add the regulator's output on the net `out`. It holds its voltage from the
/// moment the chip is built.
fn output_add(sim: &mut sim::Builder, out: NetId) -> DriverId {
    let Rails { gnd, .. } = sim.rails(sim.component()).expect("a chip is built on its rails");
    // What the output drives high from: a net inside the chip.
    let regulated = sim.net_add("VREG");
    sim.source_add(regulated, gnd, VOLTS);
    let rails = Rails { vcc: regulated, gnd };
    let (component, now) = (sim.component(), sim.now());
    let nets = sim.nets_mut();
    let driver = nets.driver_add_on(out, component, rails, OUTPUT);
    nets.drive(driver, Drive::High, now);
    driver
}

/// The regulator's output on the board.
#[derive(Clone, Copy)]
pub(crate) struct Output {
    /// Its driver, if the pin is on a net.
    pub driver: Option<DriverId>,
    /// Whether the board supplies DVDD from it.
    pub supplies_core: bool,
}

impl Output {
    /// The output of a chip with the supply pins `supplies`, of which `wired`
    /// are on nets of the board, at the pin `name`. It holds its voltage from
    /// the moment the chip is built.
    pub(crate) fn new(
        sim: &mut sim::Builder,
        supplies: &[SupplyPin],
        wired: &BTreeMap<String, NetId>,
        name: &str,
    ) -> Self {
        let Some(vout) = supply_net(supplies, wired, name) else {
            return Output { driver: None, supplies_core: false };
        };
        let driver = output_add(sim, vout);
        Output {
            driver: Some(driver),
            supplies_core: supply_net(supplies, wired, "DVDD") == Some(vout),
        }
    }
}
