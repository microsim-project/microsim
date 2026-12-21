//! How a chip is powered: its supply pins, and the rails they give it.

use std::collections::BTreeMap;

use super::{BuildError, Wiring};
use crate::sim::net::{NetId, Rails};

/// A pin of a chip's package that it is supplied through.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SupplyPin {
    /// The pin's name in the package, such as `"7"`.
    pub pin: String,
    /// What the pin carries, as the datasheet names it, such as `"VCC"`.
    pub name: String,
    pub kind: Supply,
}

/// What a [`SupplyPin`] is to the chip.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Supply {
    /// A supply, which the chip needs: on the positive rail.
    Positive,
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
}

/// Power the chip called `reference` from the nets that `wiring` puts its
/// supply pins `supplies` on.
///
/// Each pin is on the net it is given, and any other on the rails, a supply
/// on the positive and a ground on the ground.
///
/// A chip without power does nothing, so a supply or a ground that is on no
/// net is refused. So are supplies on different nets, and grounds: a chip's
/// drivers are between one pair of rails, and nothing models another.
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
    for supply in supplies {
        let rail = match supply.kind {
            Supply::Positive => wiring.rails.map(|rails| rails.vcc),
            Supply::Ground => wiring.rails.map(|rails| rails.gnd),
            Supply::Optional => None,
        };
        let net = wiring.supplies.get(&supply.pin).copied().or(rail);
        let side = match supply.kind {
            Supply::Positive => &mut positive,
            Supply::Ground => &mut ground,
            Supply::Optional => {
                pins.extend(net.map(|net| (supply.pin.clone(), net)));
                continue;
            }
        };
        let SupplyPin { pin, name, .. } = supply;
        let Some(net) = net else {
            return Err(refused(format!("its pin {pin}, {name}, is not connected")));
        };
        match *side {
            Some((other, on)) if on != net => {
                let (first, its) = (&other.pin, &other.name);
                return Err(refused(format!(
                    "its pins {first}, {its}, and {pin}, {name}, are on different nets, which is \
                     not modelled"
                )));
            }
            _ => *side = Some((supply, net)),
        }
        pins.insert(pin.clone(), net);
    }
    let rails = match (positive, ground) {
        (Some((_, vcc)), Some((_, gnd))) => Rails { vcc, gnd },
        // Not described, or not both sides: the rails power the chip.
        _ => wiring.rails.ok_or(BuildError::NoRails { reference: reference.to_owned() })?,
    };
    Ok(Power { rails, pins })
}
