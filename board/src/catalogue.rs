//! The parts of `microsim-parts` that a board can be built from.
//!
//! [`standard`] has each part with a package under the part number its
//! datasheet gives, such as `74LS00`. Their delays are parameters, which the
//! board and the simulation choose, and their supplies are checked: see
//! [`Part::described`]. A netlist that names a part more loosely, such as
//! `74189` for a 74F189, says nothing of its family or maker, so the catalogue
//! does not guess. [`Catalogue::alias`] says which part it is.
//!
//! Memories with contents are not in it, as their contents are the board's.
//! [`Part::with_contents`] makes one to place from the memory's description.
//! Nor are resistors, capacitors and crystals, whose values are quantities,
//! not part numbers: [`resistor()`], [`capacitor()`] and [`crystal()`] make
//! one, to insert under the value the netlist gives it, such as `10K`, `100nF`
//! or `16MHz`. Resistors can also be read from the netlist: see
//! [`Catalogue::resistors_read`]. [`ssm3j372r()`] makes a transistor, which has
//! no supply pins to check.

use microsim_core::sim::net::Crystal;
use microsim_core::units::Capacitance;
use microsim_parts::discrete::ssm3j372r;
use microsim_parts::logic::{
    cd4017, hc00, hc04, hc08, hc10, hc32, hc74, hc86, hc138, hc153, hc154, hc161, hc165, hc244,
    hc245, hc283, hc540, hc573, hc595, hcs138, hct04, hct138, hct139, hct151, hct161, hct574, ls00,
    ls02, ls04, ls08, ls32, ls76, ls86, ls107, ls138, ls139, ls157, ls161, ls173, ls245, ls273,
    ls283, ls593,
};
use microsim_parts::memory::{as6c62256, f189};
use microsim_parts::passive::resistor::Resistor;
use microsim_parts::passive::{capacitor, crystal, resistor};

use crate::{Catalogue, Part};

/// Each part of `microsim-parts` that has a package, by its part number.
pub fn standard() -> Catalogue {
    let mut catalogue = Catalogue::new();
    catalogue.insert("74HC00", Part::described(&hc00::SN74HC00));
    catalogue.insert("74HC04", Part::described(&hc04::SN74HC04));
    catalogue.insert("74HC08", Part::described(&hc08::SN74HC08));
    catalogue.insert("74HC10", Part::described(&hc10::SN74HC10));
    catalogue.insert("74HC138", Part::described(&hc138::SN74HC138));
    catalogue.insert("74HC153", Part::described(&hc153::SN74HC153));
    catalogue.insert("74HC154", Part::described(&hc154::CD74HC154));
    catalogue.insert("74HC161", Part::described(&hc161::SN74HC161));
    catalogue.insert("74HC165", Part::described(&hc165::SN74HC165));
    catalogue.insert("74HC244", Part::described(&hc244::SN74HC244));
    catalogue.insert("74HC245", Part::described(&hc245::SN74HC245));
    catalogue.insert("74HC283", Part::described(&hc283::CD74HC283));
    catalogue.insert("74HC32", Part::described(&hc32::SN74HC32));
    catalogue.insert("74HC540", Part::described(&hc540::SN74HC540));
    catalogue.insert("74HC573", Part::described(&hc573::SN74HC573A));
    catalogue.insert("74HC595", Part::described(&hc595::SN74HC595));
    catalogue.insert("74HC74", Part::described(&hc74::SN74HC74));
    catalogue.insert("74HC86", Part::described(&hc86::SN74HC86));
    catalogue.insert("74HCS138", Part::described(&hcs138::SN74HCS138));
    catalogue.insert("74HCT04", Part::described(&hct04::SN74HCT04));
    catalogue.insert("74HCT138", Part::described(&hct138::CD74HCT138));
    catalogue.insert("74HCT139", Part::described(&hct139::CD74HCT139));
    catalogue.insert("74HCT151", Part::described(&hct151::CD74HCT151));
    catalogue.insert("74HCT161", Part::described(&hct161::CD74HCT161));
    catalogue.insert("74HCT574", Part::described(&hct574::CD74HCT574));
    catalogue.insert("74LS00", Part::described(&ls00::SN74LS00));
    catalogue.insert("74LS02", Part::described(&ls02::SN74LS02));
    catalogue.insert("74LS04", Part::described(&ls04::SN74LS04));
    catalogue.insert("74LS08", Part::described(&ls08::SN74LS08));
    catalogue.insert("74LS32", Part::described(&ls32::SN74LS32));
    catalogue.insert("74LS76", Part::described(&ls76::SN74LS76A));
    catalogue.insert("74LS86", Part::described(&ls86::SN74LS86A));
    catalogue.insert("74LS107", Part::described(&ls107::SN74LS107A));
    catalogue.insert("74LS138", Part::described(&ls138::SN74LS138));
    catalogue.insert("74LS139", Part::described(&ls139::SN74LS139A));
    catalogue.insert("74LS157", Part::described(&ls157::SN74LS157));
    catalogue.insert("74LS161", Part::described(&ls161::SN74LS161A));
    catalogue.insert("74LS173", Part::described(&ls173::SN74LS173A));
    catalogue.insert("74LS245", Part::described(&ls245::SN74LS245));
    catalogue.insert("74LS273", Part::described(&ls273::SN74LS273));
    catalogue.insert("74LS283", Part::described(&ls283::SN74LS283));
    catalogue.insert("74LS593", Part::described(&ls593::SN74LS593));
    catalogue.insert("CD4017B", Part::described(&cd4017::CD4017B));
    catalogue.insert("74F189", Part::described(&f189::F189));
    catalogue.insert("AS6C62256", Part::described(&as6c62256::AS6C62256_55));
    catalogue
}

/// A resistor, to place on a board: a [`Resistor`], or a resistance, which is
/// one that is exact. Its parameter is `R`. See [`mod@resistor`] for what of it
/// is modelled.
pub fn resistor(resistor: impl Into<Resistor>) -> Part {
    let rows = vec![resistor.into().parameter()];
    Part::with_parameters(2, rows, |sim, pin, parameters| {
        let resistance = parameters.resistance("R", sim);
        resistor::add(sim, [pin(1), pin(2)], resistance);
    })
}

/// A capacitor of `capacitance`, to place on a board. See [`mod@capacitor`]
/// for what of it is modelled.
pub fn capacitor(capacitance: Capacitance) -> Part {
    Part::new(2, move |sim, pin| {
        capacitor::add(sim, [pin(1), pin(2)], capacitance);
    })
}

/// A crystal or a ceramic resonator with two pins, to place on a board. See
/// [`mod@crystal`] for what of it is modelled.
pub fn crystal(crystal: Crystal) -> Part {
    Part::new(2, move |sim, pin| crystal::add(sim, [pin(1), pin(2)], crystal))
}

/// The P-channel MOSFET SSM3J372R, to place on a board. Its gate is on the pin
/// 1, its source on 2 and its drain on 3. See [`mod@ssm3j372r`] for what of it
/// is modelled.
pub fn ssm3j372r() -> Part {
    Part::with_parameters(3, ssm3j372r::PARAMETERS, |sim, pin, parameters| {
        let pins = ssm3j372r::Pins { gate: pin(1), source: pin(2), drain: pin(3) };
        ssm3j372r::add(sim, pins, parameters);
    })
}
