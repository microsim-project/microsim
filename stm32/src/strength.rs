//! The pads whose output a peripheral makes stronger, such as those of an I2C
//! in Fast-mode Plus.
//!
//! The peripheral has a signal inside the chip that is high while it does. The
//! pad then drives through another kind of output of the chip's description,
//! for which it has a driver of its own. Only one of a pad's drivers drives.

use microsim_core::sim::net::{DriverId, Level, NetId, Nets};

use crate::{Context, Description};

/// A signal that selects another kind of output for some pads.
#[derive(Clone, Copy, Debug)]
pub struct Strength {
    /// The signal, such as `"SYSCFG_I2C_PB6_FMP"`.
    pub signal: &'static str,
    pub pads: Pads,
    /// The kind of output, or the four that the pad's OSPEEDR selects from.
    pub kinds: &'static [&'static str],
}

/// The pads of a [`Strength`].
#[derive(Clone, Copy, Debug)]
pub enum Pads {
    /// The pad with this name, whatever it is used as.
    Named(&'static str),
    /// The pads that carry one of these signals as their alternate function.
    Carrying(&'static [&'static str]),
}

/// A pad of a port with the drivers of a [`Strength`].
#[derive(Clone)]
pub(crate) struct Strong {
    pub pad: usize,
    /// The alternate function that the pad has to have, if it has to have one.
    pub af: Option<u32>,
    signal: NetId,
    drivers: Vec<DriverId>,
}

impl Strong {
    /// The driver that the pad drives with, if the signal selects one, where
    /// `speed` is the pad's OSPEEDR.
    pub fn selected(&self, speed: u32, nets: &Nets) -> Option<DriverId> {
        let high = nets.level(self.signal) == Level::High;
        high.then(|| self.drivers[speed as usize % self.drivers.len()])
    }

    pub fn signal(&self) -> NetId {
        self.signal
    }
}

/// The stronger outputs that the pads of port `letter` of `chip` can have,
/// whose nets are `nets`.
pub(crate) fn of_port(
    chip: &Description,
    letter: char,
    nets: [NetId; 16],
    cx: &mut Context,
) -> Vec<Strong> {
    let pin = |pad: &str| pad.strip_prefix('P')?.strip_prefix(letter)?.parse::<usize>().ok();
    let mut strong: Vec<Strong> = Vec::new();
    // The drivers of each pad for the kinds that it has already.
    let mut drivers: Vec<(usize, &[&str], Vec<DriverId>)> = Vec::new();
    for strength in chip.family.strengths {
        let pads: Vec<_> = match strength.pads {
            Pads::Named(pad) => pin(pad).map(|pad| (pad, None)).into_iter().collect(),
            Pads::Carrying(signals) => {
                let routes = chip.routes.iter();
                let routes = routes.filter(|route| signals.contains(&route.signal.as_str()));
                routes.filter_map(|route| Some((pin(&route.pin)?, Some(route.af.into())))).collect()
            }
        };
        for (pad, af) in pads {
            let has = drivers.iter().find(|has| (has.0, has.1) == (pad, strength.kinds));
            let of_pad = has.map(|has| has.2.clone()).unwrap_or_else(|| {
                let name = format!("P{letter}{pad}");
                let of_kind = |kind: &&str| cx.pad_drivers.of_kind(&name, kind);
                let kinds: Vec<_> = strength.kinds.iter().map(of_kind).collect();
                let kinds = kinds.into_iter();
                let added: Vec<_> = kinds.map(|kind| cx.sim.add_driver(nets[pad], kind)).collect();
                drivers.push((pad, strength.kinds, added.clone()));
                added
            });
            strong.push(Strong { pad, af, signal: cx.signal(strength.signal), drivers: of_pad });
        }
    }
    strong
}
