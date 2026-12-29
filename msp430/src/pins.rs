//! The pins of a chip of either family: the package of its part, the nets of
//! the pads it bonds and what the pads pull and drive through.

use std::collections::BTreeMap;

use microsim_core::chip::NoSuchPad;
use microsim_core::param::Params;
use microsim_core::sim::Builder;
use microsim_core::sim::net::{Electrical, NetId, Rails};
use microsim_desc::{Chip as Description, Pad, PadDrivers, Thresholds};

use crate::port::{Pin, Pins};

/// The drivers that peripherals drive their outputs' nets with, inside the
/// chip.
pub(crate) const INTERNAL: Electrical = Electrical::PLACEHOLDER;

/// The names of the pads of `device`, the bare ones too.
pub(crate) fn pads(device: &Description) -> Vec<String> {
    device.every_pad().map(|pad| pad.name.clone()).collect()
}

/// What the pads of the `device` that `sim` builds with `params` pull and
/// drive through.
pub(crate) fn pad_drivers(
    device: &Description,
    params: &Params,
    sim: &Builder,
) -> Result<PadDrivers, String> {
    let symbols = ["RPull", "RPull"];
    let outputs = device.checked_outputs()?;
    let Description { parameters, .. } = device;
    PadDrivers::new(symbols, &pads(device), &outputs, parameters, params, sim, sim.component())
}

/// The pins of a package, each with the pads it is bonded to.
pub(crate) type Bonds = [(String, Vec<String>)];

/// The name of `device`'s part `part`, and its package, which bonds its pads
/// to pins.
pub(crate) fn package<'a>(
    device: &'a Description,
    part: Option<&str>,
) -> Result<(&'a str, &'a Bonds), String> {
    let Some(part) = part else {
        let parts = device.parts.iter().map(|part| &part.name[..]).collect::<Vec<_>>();
        return Err(format!(
            "its part decides its pins: give it with Config::part, one of {}",
            parts.join(", ")
        ));
    };
    let Some(part) = device.parts.iter().find(|candidate| candidate.name == part) else {
        return Err(format!("it has no part {part}"));
    };
    let package = device.packages.iter().find(|package| package.name == part.package);
    let Some(package) = package else {
        return Err(format!("it has no package {}", part.package));
    };
    Ok((&part.name, &package.pins))
}

/// Each pad of a port that the `package` of `part` bonds to a pin, and RST/NMI
/// with `rst`, by the pad's name: on the board's net, where `board` puts it on
/// one, or else on one of its own, read by the ports' thresholds. A pin of
/// the board's that is no such pad is refused.
pub(crate) fn pin_nets(
    device: &Description,
    (part, package, rst): (&str, &Bonds, bool),
    board: &BTreeMap<String, NetId>,
    rails: Rails,
    sim: &mut Builder,
) -> Result<Pins, NoSuchPad> {
    let bonded = |pad: &String| package.iter().any(|(_, pads)| pads.contains(pad));
    let wired = |pad: &&Pad| pad.port.is_some() || rst && is_rst(pad);
    let pads = device.every_pad().filter(|pad| wired(pad) && bonded(&pad.name));
    let names: Vec<String> = pads.map(|pad| pad.name.clone()).collect();
    if let Some(pin) = board.keys().find(|pin| !names.contains(pin)) {
        let (chip, pin, pins) = (part.to_owned(), pin.clone(), names);
        return Err(NoSuchPad { chip, pad: pin, pads: pins });
    }
    let thresholds: Vec<_> = device.thresholds.iter().map(Thresholds::by_supply).collect();
    let mut pins = Pins::new();
    for name in names {
        let net = board.get(&name).copied().unwrap_or_else(|| sim.net_add(&name));
        let now = sim.now();
        let input = sim.nets_mut().input_add(net, rails, thresholds.clone(), now);
        pins.insert(name, Pin { net, input });
    }
    Ok(pins)
}

/// Whether `pad` is RST/NMI: the pad of the signal RST, which is no
/// peripheral's.
pub(crate) fn is_rst(pad: &Pad) -> bool {
    pad.functions.iter().any(|f| f.peripheral.is_none() && f.signal == "RST")
}

/// RST/NMI among `pins`, if the package has it.
pub(crate) fn rst_pin(device: &Description, pins: &Pins) -> Option<Pin> {
    pins.get(&device.pads.iter().find(|pad| is_rst(pad))?.name).copied()
}

/// The net of each of `pins`, by its name.
pub(crate) fn nets(pins: &Pins) -> BTreeMap<String, NetId> {
    pins.iter().map(|(name, pin)| (name.clone(), pin.net)).collect()
}
