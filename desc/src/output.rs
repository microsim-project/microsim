//! What the outputs of a chip's pads drive through, from VOL and VOH.

use std::collections::BTreeMap;

use microsim_core::param::Limits;
use microsim_core::units::{Current, Resistance};

use crate::{CHIP, Error, Parameter, STANDARD, Threshold, Values, file, invalid};

/// The outputs of a chip's pads.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Outputs {
    /// The kinds of output, by name.
    pub kinds: BTreeMap<String, Output>,
    /// The kind of each pad that is not [`STANDARD`].
    pub pads: BTreeMap<String, String>,
}

impl Outputs {
    /// The kind of output that `pad` has, if the chip describes its outputs.
    pub fn of(&self, pad: &str) -> Option<&Output> {
        self.kinds.get(self.pads.get(pad).map_or(STANDARD, String::as_str))
    }
}

/// A kind of output, such as an STM8S's high sink port.
#[derive(Clone, Debug, PartialEq)]
pub struct Output {
    /// VOL and VOH by supply, in the order of the supplies.
    pub levels: Vec<Levels>,
    /// The absolute maximum rating of the current that a pin sinks, if the
    /// datasheet gives one.
    pub max_sink: Option<Current>,
    /// The same of the current that it sources.
    pub max_source: Option<Current>,
    pub checked: bool,
}

/// VOL and VOH from a supply voltage up to the next one's.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Levels {
    /// The VCC, in volts, that they are given at.
    pub vcc: f64,
    /// VOL, the highest voltage of an output that drives low.
    pub low: Level,
    /// VOH, the lowest voltage of an output that drives high, unless the kind
    /// never does.
    pub high: Option<Level>,
    pub checked: bool,
}

/// The voltage of an output that carries a current.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Level {
    pub at: Threshold,
    pub current: Current,
}

impl Levels {
    /// What an output drives low through, in ohms: the straight line through
    /// VOL. It is the most that the resistance may be.
    pub fn low_ohms(&self) -> f64 {
        self.low.at.at(self.vcc) / self.low.current.as_amps()
    }

    /// What an output drives high through, in the same way, if it does.
    pub fn high_ohms(&self) -> Option<f64> {
        let high = self.high?;
        Some((self.vcc - high.at.at(self.vcc)) / high.current.as_amps())
    }
}

/// The outputs that `chip` gives, and the kinds of its pads.
pub(crate) fn outputs(chip: &file::Chip) -> Result<Outputs, Error> {
    let mut kinds = BTreeMap::new();
    for (name, given) in &chip.output {
        if given.levels.is_empty() {
            return invalid(CHIP, format!("output {name} has no levels"));
        }
        let mut levels: Vec<Levels> = Vec::new();
        for row in &given.levels {
            let level = |level: &file::Level| Level {
                at: Threshold { of_vcc: level.of_vcc, volts: level.volts },
                current: level.current.0,
            };
            let vcc = row.vcc;
            // Written so that a voltage that is not a number fails.
            let after = vcc > levels.last().map_or(0.0, |last| last.vcc);
            if !after {
                return invalid(CHIP, format!("output {name} at {vcc} V is not after the last"));
            }
            let row = Levels {
                vcc,
                low: level(&row.low),
                high: row.high.as_ref().map(level),
                checked: row.checked,
            };
            let real = |ohms: f64| ohms > 0.0 && ohms.is_finite();
            let mut ends = [Some(row.low), row.high].into_iter().flatten();
            let within = ends.all(|end| end.at.at(vcc) < vcc && end.at.at(vcc) > 0.0);
            if !within || !real(row.low_ohms()) || !row.high_ohms().is_none_or(real) {
                return invalid(
                    CHIP,
                    format!("output {name} at {vcc} V is not between the rails, with a current"),
                );
            }
            levels.push(row);
        }
        let maximum = |what, given: Option<&file::Amount<Current>>| match given {
            Some(&file::Amount(Current::ZERO)) => {
                invalid(CHIP, format!("output {name} may {what} no current"))
            }
            given => Ok(given.map(|amount| amount.0)),
        };
        let output = Output {
            levels,
            max_sink: maximum("sink", given.max_sink.as_ref())?,
            max_source: maximum("source", given.max_source.as_ref())?,
            checked: given.checked,
        };
        kinds.insert(name.clone(), output);
    }
    let mut pads = BTreeMap::new();
    for (pad, given) in &chip.pad {
        let Some(kind) = &given.output else { continue };
        if !kinds.contains_key(kind) {
            return invalid(CHIP, format!("pad {pad} has the output {kind}, which is not given"));
        }
        pads.insert(pad.clone(), kind.clone());
    }
    Ok(Outputs { kinds, pads })
}

/// What a test can set the resistances of the outputs as: ROL and ROH, each at
/// most the highest that the datasheet has for any output. Its own symbols are
/// VOL and VOH.
pub(crate) fn resistances(outputs: &Outputs) -> Vec<Parameter> {
    let levels = || outputs.kinds.values().flat_map(|kind| &kind.levels);
    let checked =
        outputs.kinds.values().all(|kind| kind.checked) && levels().all(|row| row.checked);
    let highest = |symbol: &str, level: &str, ohms: Option<f64>| {
        let maximum = Some(Resistance::from_uohms((ohms? * 1e6).round() as u64));
        Some(Parameter {
            symbol: symbol.to_owned(),
            description: format!("Resistance of an output that drives {level}"),
            values: Values::Resistance(Limits { minimum: None, typical: None, maximum }),
            conditions: None,
            checked,
        })
    };
    let low = levels().map(Levels::low_ohms).reduce(f64::max);
    let high = levels().filter_map(Levels::high_ohms).reduce(f64::max);
    [highest(LOW, "low", low), highest(HIGH, "high", high)].into_iter().flatten().collect()
}

/// The parameter for the resistance of an output that drives low, and that of
/// one that drives high.
pub(crate) const LOW: &str = "ROL";
pub(crate) const HIGH: &str = "ROH";
