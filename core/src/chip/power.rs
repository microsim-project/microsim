//! How a chip is powered: its supply pins, and the rails they give it.

use std::collections::{BTreeMap, BTreeSet};

use super::{BuildError, SpeedGrade, Wiring};
use crate::finding::{Finding, FindingKind, interned};
use crate::param::Limits;
use crate::sim::net::{InputId, Level, NetId, Nets, Rails};
use crate::sim::{Builder, Time, first};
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
    /// How fast the chip may be clocked at a voltage of the supply, if the
    /// datasheet limits it by that.
    pub speed: Option<SpeedGrade>,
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
    /// A supply that keeps a part of the chip running while the others are off,
    /// such as a battery's. The chip needs it, and it may be on a net of its
    /// own.
    Backup,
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
    /// The supplies that the chip needs, each once for all its pins.
    pub supplies: Vec<Supplied>,
}

/// A supply that a chip needs, on the net of its pins.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Supplied {
    /// As in [`SupplyPin::name`].
    pub name: String,
    pub net: NetId,
    pub range: Option<Limits<Voltage>>,
    pub speed: Option<SpeedGrade>,
    /// Whether the chip drives the supply itself, so that it is off with the
    /// chip.
    pub own: bool,
    /// Whether it is a [`Supply::Backup`].
    pub backup: bool,
}

/// The comparators that watch one supply.
struct Watched {
    supply: Supplied,
    /// High while the supply is not below 0 V, as one the wrong way around
    /// is.
    forward: InputId,
    /// High while the supply has any voltage above 0 V.
    on: InputId,
    /// High while the supply is at its minimum or above, if it has one.
    enough: Option<InputId>,
    /// High while the supply is above its maximum, if it has one.
    over: Option<InputId>,
}

/// The smallest step from no voltage to one, or past a maximum.
const STEP: Voltage = Voltage::from_uv(1);

impl Watched {
    /// Start to watch `supply` above `gnd`.
    fn new(sim: &mut Builder, supply: Supplied, gnd: NetId) -> Self {
        let now = sim.now();
        let mut at =
            |volts: Voltage| sim.nets_mut().add_crossing(supply.net, gnd, volts.as_volts(), now);
        let (forward, on) = (at(Voltage::from_uv(0)), at(STEP));
        let enough = supply.range.and_then(|range| range.minimum).map(&mut at);
        let maximum = supply.range.and_then(|range| range.maximum);
        let over = maximum.map(|volts| at(Voltage::from_uv(volts.as_uv() + STEP.as_uv())));
        Watched { supply, forward, on, enough, over }
    }

    /// What is wrong with the supply now, if anything.
    fn wrong(&self, nets: &Nets) -> Option<FindingKind> {
        let is =
            |input: Option<InputId>, level| input.is_some_and(|input| nets.reading(input) == level);
        match nets.reading(self.on) {
            Level::High if is(self.enough, Level::Low) || is(self.over, Level::High) => {
                Some(FindingKind::SupplyRange)
            }
            Level::High => None,
            Level::Low if is(Some(self.forward), Level::Low) => Some(FindingKind::SupplyRange),
            Level::Low => Some(FindingKind::Unpowered),
            _ => Some(FindingKind::UnknownVoltage),
        }
    }

    /// What a finding of `kind` calls the supply: its name, and its range
    /// where the finding is about that.
    fn name(&self, kind: FindingKind) -> &'static str {
        let Supplied { name, range, .. } = &self.supply;
        let range = range.filter(|_| kind == FindingKind::SupplyRange);
        interned(match range.map(|range| (range.minimum, range.maximum)) {
            Some((Some(minimum), Some(maximum))) => format!("{name} ({minimum} to {maximum})"),
            Some((Some(minimum), None)) => format!("{name} (from {minimum})"),
            Some((None, Some(maximum))) => format!("{name} (up to {maximum})"),
            _ => name.clone(),
        })
    }
}

/// Watch `supplies` for as long as the simulation runs, and report each that is
/// off, that has no known voltage above `gnd`, or that is outside its range,
/// whenever that begins.
pub fn watch_supplies(sim: &mut Builder, supplies: Vec<Supplied>, gnd: NetId) {
    watch(sim, supplies, None, gnd);
}

/// Watch `supplies` as [`watch_supplies`] does, and `backup`, such as a
/// battery, which takes over when they are off.
///
/// While the backup is on, it is no finding that a supply is off. That the
/// backup is off never is.
pub fn watch_backed_up(sim: &mut Builder, supplies: Vec<Supplied>, backup: Supplied, gnd: NetId) {
    watch(sim, supplies, Some(backup), gnd);
}

fn watch(sim: &mut Builder, supplies: Vec<Supplied>, backup: Option<Supplied>, gnd: NetId) {
    if supplies.is_empty() {
        return;
    }
    let nets: BTreeSet<NetId> = supplies.iter().chain(&backup).map(|supply| supply.net).collect();
    let mut watched: Vec<_> =
        supplies.into_iter().map(|supply| Watched::new(sim, supply, gnd)).collect();
    let backup_on = backup.map(|backup| {
        watched.push(Watched::new(sim, backup, gnd));
        (watched.len() - 1, watched[watched.len() - 1].on)
    });
    sim.spawn(|cx| async move {
        let mut before = vec![None; watched.len()];
        loop {
            let changes: Vec<_> = nets.iter().map(|&net| cx.changed(net)).collect();
            // A supply that the component makes itself is off with it, and
            // comes in the instant in which the component's own returns.
            let powered = cx.nets(|nets| nets.is_powered(cx.component));
            let since = cx.nets(|nets| nets.power_since(cx.component));
            let returns = powered && since.is_some_and(|at| at > Time::ZERO && at == cx.now());
            let own_off = !powered || returns;
            let look_again = returns.then(|| cx.delay(Time::from_ps(1)));
            // Whether each may be off now.
            let may_be_off = |index| {
                backup_on.is_some_and(|(backup, on)| {
                    index == backup || cx.nets(|nets| nets.reading(on)) == Level::High
                })
            };
            for (index, (watched, before)) in watched.iter().zip(&mut before).enumerate() {
                let wrong = cx.nets(|nets| watched.wrong(nets));
                let wrong = wrong
                    .filter(|&kind| kind != FindingKind::Unpowered || !may_be_off(index))
                    .filter(|_| !(watched.supply.own && own_off));
                if let Some(kind) = wrong
                    && wrong != *before
                {
                    let (net, by) = (Some(watched.supply.net), watched.name(kind));
                    cx.report(Finding { kind, net, time: cx.now(), by, component: () });
                }
                *before = wrong;
            }
            first(changes.into_iter().chain(look_again)).await;
        }
    });
}

/// The voltage that suits all `supplies` on one net, if they have ranges:
/// the first typical value that a datasheet gives, or else the lowest
/// maximum, at which a chip can run at its full speed.
pub(super) fn nominal(supplies: &[SupplyPin]) -> Option<Voltage> {
    // One that the chip makes itself is not on the net.
    let ranges = || supplies.iter().filter(|s| s.from.is_none()).filter_map(|supply| supply.range);
    let typical = ranges().find_map(|range| range.typical);
    typical.or_else(|| ranges().filter_map(|range| range.maximum).min())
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
/// [`Supply::Separate`] or [`Supply::Backup`] may be on another net than the
/// rest, but its own pins may not be apart.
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
            Supply::Positive | Supply::Separate | Supply::Backup => {
                wiring.rails.map(|rails| rails.vcc)
            }
            Supply::Ground => wiring.rails.map(|rails| rails.gnd),
            Supply::Optional => None,
        };
        let net = wiring.supplies.get(&supply.pin).copied().or(rail);
        let other = match supply.kind {
            Supply::Positive => positive,
            Supply::Separate | Supply::Backup => separate.get(&supply.name[..]).copied(),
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
            Supply::Separate | Supply::Backup => _ = separate.insert(name, (supply, net)),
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
    let needed = supplies.iter().filter(|supply| {
        matches!(supply.kind, Supply::Positive | Supply::Separate | Supply::Backup)
    });
    let driven = |from: &str| {
        let mut from = supplies.iter().filter(|supply| supply.name == from);
        from.find_map(|supply| pins.get(&supply.pin).copied())
    };
    let mut needs: Vec<Supplied> = Vec::new();
    for SupplyPin { pin, name, kind, range, speed, from } in needed {
        let net = pins[pin];
        let supplied = Supplied {
            name: name.clone(),
            net,
            range: *range,
            speed: speed.clone(),
            own: from.as_deref().is_some_and(|from| driven(from) == Some(net)),
            backup: *kind == Supply::Backup,
        };
        if !needs.contains(&supplied) {
            needs.push(supplied);
        }
    }
    Ok(Power { rails, pins, supplies: needs })
}
