//! How a chip is powered: its supply pins, and the rails they give it.

use std::collections::{BTreeMap, BTreeSet};

use super::{BuildError, Wiring};
use crate::param::Limits;
use crate::sim::net::{NetId, Rails};
use crate::units::Voltage;

/// A pin of a chip's package that it is supplied through.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SupplyPin {
    /// The pin's name in the package, such as `"7"`.
    pub pin: String,
    /// What the pin carries, as the datasheet names it, such as `"VCC"`.
    pub name: String,
    pub kind: Supply,
    /// The voltages above the ground that the datasheet lets the supply
    /// have, if it gives them.
    pub range: Option<Limits<Voltage>>,
    /// The name of the supply pin that the chip itself drives with this
    /// supply, if it can, such as `"VREG_VOUT"` for DVDD. See
    /// [`wire_own_supplies`].
    pub from: Option<String>,
}

/// What a [`SupplyPin`] is to the chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Supply {
    /// A supply, which the chip needs: on the positive rail.
    Positive,
    /// A supply that the chip needs and no modelled pad is on, such as one
    /// for the core alone. It may be on a net of its own.
    Separate,
    /// A ground, which the chip needs: on the ground rail.
    Ground,
    /// A pin the chip runs without, such as one for a reference.
    Optional,
}

/// The supply pins of a chip on the nets of its board, and the rails that
/// these make.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Power {
    pub rails: Rails,
    /// The net of each supply pin that is on one, by the pin's name.
    pub pins: BTreeMap<String, NetId>,
    /// The nets of supplies that are not the positive rail.
    pub separate: BTreeSet<NetId>,
}

/// Wire each supply that a chip makes for itself to the pin that it drives.
///
/// Such as the RP2040's DVDD to VREG_VOUT, as the rails are not at a voltage
/// for it. It is so where `wiring` has rails and puts none of the supply's
/// pins on a net. If the pin that is driven is on no net, it gets one from
/// `add_net`, which is given its name.
pub fn wire_own_supplies(
    supplies: &[SupplyPin],
    wiring: &mut Wiring,
    mut add_net: impl FnMut(&str) -> NetId,
) {
    if wiring.rails.is_none() {
        return;
    }
    let pins = |name: &str| -> Vec<&String> {
        supplies.iter().filter(|supply| supply.name == name).map(|supply| &supply.pin).collect()
    };
    let made: BTreeMap<&str, &str> = supplies
        .iter()
        .filter_map(|supply| Some((&supply.name[..], supply.from.as_deref()?)))
        .collect();
    for (name, from) in made {
        let (own, driven) = (pins(name), pins(from));
        if own.iter().any(|&pin| wiring.supplies.contains_key(pin)) {
            continue;
        }
        let net = driven.iter().find_map(|&pin| wiring.supplies.get(pin).copied());
        let net = net.unwrap_or_else(|| add_net(from));
        for pin in own.into_iter().chain(driven) {
            wiring.supplies.entry(pin.clone()).or_insert(net);
        }
    }
}

/// Power the chip called `reference` from the nets that `wiring` puts its
/// supply pins `supplies` on.
///
/// Each pin is on the net it is given, and any other on the rails, a supply
/// on the positive and a ground on the ground.
///
/// A chip without power does nothing, so a supply or a ground that is on no
/// net is refused. So are supplies on different nets, and grounds: a chip's
/// drivers are between one pair of rails, and nothing models another. A
/// [`Supply::Separate`] may be on another net than the rest, but its own pins
/// may not be apart.
///
/// A chip whose supply pins are not described is powered by the rails as a
/// whole.
pub fn power(
    reference: &str,
    supplies: &[SupplyPin],
    wiring: &Wiring,
) -> Result<Power, BuildError> {
    let refused = |why: String| BuildError::Power { reference: reference.to_owned(), why };
    let described = |pin: &String| supplies.iter().any(|supply| &supply.pin == pin);
    if let Some(pin) = wiring.supplies.keys().find(|pin| !described(pin)) {
        return Err(refused(format!("it has no supply pin {pin}")));
    }
    let mut pins = BTreeMap::new();
    let mut positive: Option<(&SupplyPin, NetId)> = None;
    let mut ground: Option<(&SupplyPin, NetId)> = None;
    let mut separate: BTreeMap<&str, (&SupplyPin, NetId)> = BTreeMap::new();
    for supply in supplies {
        let rail = match supply.kind {
            Supply::Positive | Supply::Separate => wiring.rails.map(|rails| rails.vcc),
            Supply::Ground => wiring.rails.map(|rails| rails.gnd),
            Supply::Optional => None,
        };
        let net = wiring.supplies.get(&supply.pin).copied().or(rail);
        let other = match supply.kind {
            Supply::Positive => positive,
            Supply::Separate => separate.get(&supply.name[..]).copied(),
            Supply::Ground => ground,
            Supply::Optional => {
                pins.extend(net.map(|net| (supply.pin.clone(), net)));
                continue;
            }
        };
        let SupplyPin { pin, name, .. } = supply;
        let Some(net) = net else {
            return Err(refused(format!("its pin {pin}, {name}, is not connected")));
        };
        if let Some((other, on)) = other
            && on != net
        {
            let (first, its) = (&other.pin, &other.name);
            return Err(refused(format!(
                "its pins {first}, {its}, and {pin}, {name}, are on different nets, which is not \
                 modelled"
            )));
        }
        match supply.kind {
            Supply::Separate => _ = separate.insert(name, (supply, net)),
            Supply::Ground => ground = Some((supply, net)),
            _ => positive = Some((supply, net)),
        }
        pins.insert(pin.clone(), net);
    }
    let rails = match (positive, ground) {
        (Some((_, vcc)), Some((_, gnd))) => Rails { vcc, gnd },
        // Not described, or not both sides: the rails power the chip.
        _ => wiring.rails.ok_or(BuildError::NoRails { reference: reference.to_owned() })?,
    };
    let separate = separate.values().map(|&(_, net)| net).filter(|&net| net != rails.vcc);
    Ok(Power { rails, pins, separate: separate.collect() })
}
