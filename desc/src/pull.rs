//! The pull resistors of a chip's pads, from its parameters.

use std::collections::BTreeMap;

use microsim_core::ComponentId;
use microsim_core::param::Params;
use microsim_core::sim::Sim;
use microsim_core::sim::net::Electrical;
use microsim_core::units::Resistance;

use crate::Parameter;

/// What each pad of a chip pulls through.
///
/// A chip has one resistance for its pull-ups and one for its pull-downs, as
/// the pads of one die are alike. A test can set that of a single pad, as
/// `RPU(PD2)` with [`set_param`](crate::set_param).
#[derive(Clone, Debug)]
pub struct Pulls {
    chip: Electrical,
    /// The pads that have a resistance of their own.
    pads: BTreeMap<String, Electrical>,
}

/// Those of a chip whose description does not have them: see
/// [`Electrical::PLACEHOLDER`].
impl Default for Pulls {
    fn default() -> Pulls {
        Pulls { chip: Electrical::PLACEHOLDER, pads: BTreeMap::new() }
    }
}

impl Pulls {
    /// The pulls of `component` in `sim`, whose datasheet calls the resistance
    /// of a pull-up `up` and that of a pull-down `down`, for the chip's `pads`.
    /// Those that are not among its `parameters` stay as [`Pulls::default`] has
    /// them.
    pub fn new(
        [up, down]: [&str; 2],
        pads: &[String],
        parameters: &[Parameter],
        params: &Params,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<Pulls, String> {
        let described = |symbol| parameters.iter().find(|parameter| parameter.symbol == symbol);
        let (up, down) = (described(up), described(down));
        let ohms = |parameter: &Parameter| {
            let resistance = parameter.resistance_in(params, sim, component);
            resistance.map(Resistance::as_ohms)
        };
        let mut pulls = Pulls::default();
        if let Some(up) = up {
            pulls.chip.pull_up = ohms(up)?;
        }
        if let Some(down) = down {
            pulls.chip.pull_down = ohms(down)?;
        }
        for pad in pads {
            let own = |parameter: Option<&Parameter>| {
                let of_pad = parameter.map(|parameter| Parameter {
                    symbol: format!("{}({pad})", parameter.symbol),
                    ..parameter.clone()
                });
                let set = of_pad.filter(|parameter| params.is_set(&parameter.symbol));
                set.map(|parameter| ohms(&parameter)).transpose()
            };
            let (up, down) = (own(up)?, own(down)?);
            if up.is_some() || down.is_some() {
                let electrical = Electrical {
                    pull_up: up.unwrap_or(pulls.chip.pull_up),
                    pull_down: down.unwrap_or(pulls.chip.pull_down),
                    ..pulls.chip
                };
                pulls.pads.insert(pad.clone(), electrical);
            }
        }
        Ok(pulls)
    }

    /// What the driver of `pad`, such as `"PD2"`, pulls through.
    pub fn of(&self, pad: &str) -> Electrical {
        self.pads.get(pad).copied().unwrap_or(self.chip)
    }
}
