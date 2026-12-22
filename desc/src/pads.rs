//! What a chip's pads pull and drive through, from its outputs and parameters.

use std::collections::BTreeMap;

use microsim_core::ComponentId;
use microsim_core::param::Params;
use microsim_core::sim::Sim;
use microsim_core::sim::net::{Electrical, Electricals};
use microsim_core::units::{Current, Resistance};

use crate::output::{HIGH, LOW};
use crate::{Output, Outputs, Parameter};

/// What each pad of a chip pulls and drives through.
///
/// A chip has one resistance for its pull-ups and one for its pull-downs, as
/// the pads of one die are alike. A test can set that of a single pad, as
/// `RPU(PD2)` with [`set_param`](crate::set_param).
///
/// A pad drives through the resistance that VOL and VOH give its kind of output
/// at the supply: see [`Outputs`]. They are limits, and nothing says how much
/// less it is, so it is that whatever [`Param`](microsim_core::param::Param) is
/// chosen. A test can set a resistance that was measured, as `ROL` and `ROH` or
/// `ROL(PD2)`, which it has at every supply.
#[derive(Clone, Debug, Default)]
pub struct PadDrivers {
    outputs: Outputs,
    chip: Through,
    /// The pads that have a resistance of their own.
    pads: BTreeMap<String, Through>,
}

/// The resistances in ohms that are the same at every supply.
#[derive(Clone, Copy, Debug, Default)]
struct Through {
    up: Option<f64>,
    down: Option<f64>,
    low: Option<f64>,
    high: Option<f64>,
}

impl PadDrivers {
    /// The pads of `component` in `sim`, with `outputs`, whose datasheet calls
    /// the resistance of a pull-up `up` and that of a pull-down `down`, for the
    /// chip's `pads`. A pad whose resistance is a parameter of its own, as
    /// `RPU(NRST)` is, has that. Those that are not among its `parameters`, and
    /// outputs that are not given, are as [`Electrical::PLACEHOLDER`] has them.
    pub fn new(
        [up, down]: [&str; 2],
        pads: &[String],
        outputs: &Outputs,
        parameters: &[Parameter],
        params: &Params,
        sim: &Sim,
        component: ComponentId,
    ) -> Result<PadDrivers, String> {
        let described =
            |symbol: &str| parameters.iter().find(|parameter| parameter.symbol == symbol);
        let ohms = |parameter: &Parameter| {
            let resistance = parameter.resistance_in(params, sim, component);
            resistance.map(Resistance::as_ohms)
        };
        let pull = |symbol| described(symbol).map(ohms).transpose();
        // One of the datasheet's own values is what the outputs have anyway.
        let output = |symbol: &str| params.explicit(symbol).map(Resistance::as_ohms);
        let chip =
            Through { up: pull(up)?, down: pull(down)?, low: output(LOW), high: output(HIGH) };
        let mut own = BTreeMap::new();
        for pad in pads {
            let pull = |symbol| {
                let own = format!("{symbol}({pad})");
                // The STM8S has Rpu for its ports and RPU(NRST) for NRST.
                let named = |other: &&Parameter| other.symbol.eq_ignore_ascii_case(&own);
                if let Some(parameter) = parameters.iter().find(named) {
                    return ohms(parameter).map(Some);
                }
                let of_pad = described(symbol).filter(|_| params.is_set(&own));
                of_pad.map(|given| ohms(&Parameter { symbol: own, ..given.clone() })).transpose()
            };
            let output = |symbol| output(&format!("{symbol}({pad})"));
            let set =
                Through { up: pull(up)?, down: pull(down)?, low: output(LOW), high: output(HIGH) };
            if [set.up, set.down, set.low, set.high].iter().any(Option::is_some) {
                let through = Through {
                    up: set.up.or(chip.up),
                    down: set.down.or(chip.down),
                    low: set.low.or(chip.low),
                    high: set.high.or(chip.high),
                };
                own.insert(pad.clone(), through);
            }
        }
        Ok(PadDrivers { outputs: outputs.clone(), chip, pads: own })
    }

    /// What the driver of `pad`, such as `"PD2"`, pulls and drives through.
    pub fn of(&self, pad: &str) -> Electricals {
        self.with(pad, self.outputs.of(pad))
    }

    /// What it does as the kind of output `kind`, for a pad that has several
    /// and a register that selects one, as the RP2040's drive strengths. One
    /// that the chip does not describe is as [`Electrical::PLACEHOLDER`] has
    /// it.
    ///
    /// A resistance that a test sets holds for all of them.
    pub fn of_kind(&self, pad: &str, kind: &str) -> Electricals {
        self.with(pad, self.outputs.kinds.get(kind))
    }

    fn with(&self, pad: &str, output: Option<&Output>) -> Electricals {
        let through = self.pads.get(pad).copied().unwrap_or(self.chip);
        let placeholder = Electrical::PLACEHOLDER;
        // Each way unless the row says otherwise. A kind of output that never
        // drives high has no resistance for it, and never uses the one here.
        let electrical = |low: f64, high: Option<f64>| {
            let most = |given: fn(&Output) -> Option<Current>| {
                output.and_then(given).map_or(f64::INFINITY, Current::as_amps)
            };
            Electrical {
                low: through.low.unwrap_or(low),
                high: through.high.or(high).unwrap_or(placeholder.high),
                pull_up: through.up.unwrap_or(placeholder.pull_up),
                pull_down: through.down.unwrap_or(placeholder.pull_down),
                max_sink: most(|output| output.max_sink),
                max_source: most(|output| output.max_source),
            }
        };
        let Some(output) = output else { return electrical(placeholder.low, None).into() };
        let rows = output.levels.iter();
        Electricals::by_supply(
            rows.map(|row| (row.vcc, electrical(row.low_ohms(), row.high_ohms()))),
        )
    }
}
