//! A chip that loses its supply, and starts again when it returns.
//!
//! A chip runs while the supply that its pads are on has a voltage above its
//! ground. When it has none, the chip releases its pins and does nothing. When
//! the supply returns, the pins are first driven as the chip was built, and in
//! the next round of that instant the chip starts with a power-on reset, for
//! which volatile memory is as nothing has written it. So the reset logic sees
//! the levels that the pins have with the chip's own pulls. While nobody knows
//! the voltage, the chip runs.
//!
//! One of several supplies that is off alone stops nothing, and is only a
//! finding.
//!
//! What a chip does on a supply between 0 V and its lowest operating voltage is
//! for its own power-on reset and brown-out detector.

use std::collections::BTreeMap;

use super::Supplied;
use crate::fault::ComponentFault;
use crate::finding::ComponentId;
use crate::sim::net::{Drive, DriverId, InputId, Level, NetId, Nets};
use crate::sim::{Builder, DeviceCx, Effect, Time};

/// What each driver of a chip drives.
pub(super) type Drives = BTreeMap<DriverId, Drive>;

/// Whether a chip has its supply, and what its pins do without.
pub(super) struct PowerSwitch {
    component: ComponentId,
    /// High while a backup supply has a voltage, for each that is on another
    /// net than the chip's supply.
    backups: Vec<InputId>,
    /// What the chip's drivers drive as it is built.
    built: Drives,
    state: State,
}

enum State {
    On,
    Off {
        since: Time,
        /// What the chip drove as it lost its supply.
        drove: Drives,
    },
    /// The supply is back and the pins are as built. The chip starts in the
    /// next round.
    Rising {
        drove: Drives,
    },
}

/// What a chip does about its supply as it is polled.
pub(super) enum Supplying {
    /// It has it, as before.
    On,
    /// It has just lost it.
    Lost,
    /// It has none.
    Off,
    /// It has it again, and starts now. It last drove this.
    Returned(Drives),
}

impl PowerSwitch {
    /// Watch the supply `vcc` above `gnd` of the chip being built, and the
    /// backup supplies among `supplies`. The chip is built, but for its device.
    pub(super) fn new(
        sim: &mut Builder,
        vcc: NetId,
        gnd: NetId,
        supplies: &[Supplied],
    ) -> PowerSwitch {
        let (component, now) = (sim.component(), sim.now());
        let nets = sim.nets_mut();
        nets.power_from(component, &[vcc], gnd, now);
        let backups = supplies.iter().filter(|supply| supply.backup && supply.net != vcc);
        let backups = backups.map(|supply| nets.add_supply_crossing(supply.net, gnd, now));
        let backups = backups.collect();
        let built = nets.drives_of(component).collect();
        PowerSwitch { component, backups, built, state: State::On }
    }

    /// Whether the chip has no supply, or has yet to start with it.
    pub(super) fn is_off(&self) -> bool {
        !matches!(self.state, State::On)
    }

    /// When to look at the backup supplies, once the instant is over in which
    /// the supply went off, as they may go off in it too.
    pub(super) fn deadline(&self, now: Option<Time>) -> Option<Time> {
        let State::Off { since, .. } = self.state else { return None };
        let look = since + Time::from_ps(1);
        (!self.backups.is_empty() && now.is_none_or(|now| now < look)).then_some(look)
    }

    /// Follow the supply, and drive the pins as that asks.
    pub(super) fn follow(&mut self, cx: &mut DeviceCx) -> Supplying {
        let on = cx.nets.is_powered(self.component);
        match std::mem::replace(&mut self.state, State::On) {
            State::On if on => Supplying::On,
            State::On => {
                let drove: Drives = cx.nets.drives_of(self.component).collect();
                self.switch_off(drove, cx);
                Supplying::Lost
            }
            State::Off { drove, .. } if on => {
                for (&driver, &drive) in &self.built {
                    cx.drive(driver, drive);
                }
                self.state = State::Rising { drove };
                cx.wake_at(cx.time);
                Supplying::Off
            }
            off @ State::Off { .. } => {
                self.state = off;
                Supplying::Off
            }
            State::Rising { drove } if on => Supplying::Returned(drove),
            State::Rising { drove } => {
                self.switch_off(drove, cx);
                Supplying::Off
            }
        }
    }

    fn switch_off(&mut self, drove: Drives, cx: &mut DeviceCx) {
        for &driver in drove.keys() {
            // The chip may have driven the net at its clock's next edge.
            let time = cx.time.max(cx.nets.last_change_of(driver));
            cx.effects.push(Effect::Drive { driver, drive: Drive::HighZ, time });
        }
        self.state = State::Off { since: cx.time, drove };
    }

    /// Have the chip have driven `drove` as it lost its supply.
    pub(super) fn set_drove(&mut self, drove: Drives) {
        if let State::Off { drove: before, .. } = &mut self.state {
            *before = drove;
        }
    }

    /// What the chip's drivers drive as it is built.
    pub(super) fn built(&self) -> &Drives {
        &self.built
    }

    /// The fault of a chip that is off while a backup supply is on, as that
    /// keeps a part of it running.
    pub(super) fn check_backups(&self, nets: &Nets, now: Time) -> Result<(), ComponentFault> {
        let State::Off { since, .. } = self.state else { return Ok(()) };
        if now > since && self.backups.iter().any(|&on| nets.reading(on) != Level::Low) {
            return Err(ComponentFault::Unmodelled {
                what: "a backup supply that is on while the chip's supply is off",
            });
        }
        Ok(())
    }
}

/// Have each driver of `drove` that `effects` do not change drive what it did.
///
/// A chip that resets says what the drivers that the reset changes drive. The
/// others are at what its peripherals last drove, as far as those know.
pub(super) fn keep_drives(drove: Drives, effects: &mut Vec<Effect>, built: &Drives, time: Time) {
    let mut left = drove;
    left.retain(|driver, drive| built.get(driver) != Some(drive));
    for effect in &*effects {
        if let Effect::Drive { driver, .. } = effect {
            left.remove(driver);
        }
    }
    effects.extend(left.into_iter().map(|(driver, drive)| Effect::Drive { driver, drive, time }));
}
