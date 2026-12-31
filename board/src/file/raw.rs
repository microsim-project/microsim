//! A board file as it is written, before it is checked.

use std::collections::BTreeMap;
use std::fmt;
use std::str::FromStr;

use microsim_core::param::Param;
use microsim_core::units::{Capacitance, Ratio};
use serde::Deserialize;

use super::{Error, Kind, Part, Source, Transistor, Value, invalid, list, quantity, wiring};

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct File {
    pub name: String,
    pub firmware: Option<Firmware>,
    #[serde(default)]
    pub power: BTreeMap<String, Supply>,
    #[serde(default)]
    pub pin: BTreeMap<String, String>,
    #[serde(default)]
    pub component: BTreeMap<String, Component>,
    #[serde(default)]
    pub allow: Allow,
}

#[derive(Default, Deserialize)]
#[serde(deny_unknown_fields, rename_all = "kebab-case")]
pub struct Allow {
    #[serde(default)]
    pub floating_inputs: Vec<String>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Firmware {
    pub component: String,
    pub address: Option<u32>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Supply {
    pub voltage: String,
    pub reference: String,
}

/// A component of any kind, with the keys of all of them.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Component {
    part: Option<String>,
    board: Option<String>,
    resistor: Option<String>,
    capacitor: Option<String>,
    crystal: Option<String>,
    resonator: Option<String>,
    transistor: Option<String>,

    #[serde(default)]
    pin: BTreeMap<String, String>,

    firmware: Option<String>,
    contents: Option<String>,
    memory: Option<BTreeMap<String, String>>,
    fuse: Option<BTreeMap<String, u32>>,
    revision: Option<String>,
    param: Option<BTreeMap<String, String>>,
    tolerance: Option<String>,
    capacitors: Option<String>,
}

/// The keys that say what a component is.
const KINDS: &str = "part, board, resistor, capacitor, crystal, resonator or transistor";

impl Component {
    /// The component at `key`, if it is of one kind and has only the keys that
    /// its kind takes.
    pub fn check(mut self, key: &str) -> Result<super::Component, Error> {
        let pins = wiring(&format!("{key}.pin"), std::mem::take(&mut self.pin))?;
        let kind = self.kind(key)?;
        self.check_nothing_left(key)?;
        if let Some(names) = kind.pins()
            && let Some(pin) = pins.keys().find(|pin| !names.contains(&&pin[..]))
        {
            let why = format!("there is no such pin: they are {}", list(names));
            return invalid(format!("{key}.pin.{pin}"), why);
        }
        Ok(super::Component { kind, pins })
    }

    /// Take the kind of the component and the keys that belong to it.
    fn kind(&mut self, key: &str) -> Result<Kind, Error> {
        let kinds = [
            ("part", self.part.take()),
            ("board", self.board.take()),
            ("resistor", self.resistor.take()),
            ("capacitor", self.capacitor.take()),
            ("crystal", self.crystal.take()),
            ("resonator", self.resonator.take()),
            ("transistor", self.transistor.take()),
        ];
        let mut given = kinds.into_iter().filter_map(|(kind, value)| Some((kind, value?)));
        let Some((kind, value)) = given.next() else {
            return invalid(key, format!("nothing says what it is: it needs a {KINDS}"));
        };
        if let Some((other, _)) = given.next() {
            return invalid(key, format!("it is both a {kind} and a {other}"));
        }
        let at = format!("{key}.{kind}");
        if value.is_empty() {
            return invalid(at, "it is empty");
        }
        Ok(match kind {
            "part" => Kind::Part(self.part(key, value)?),
            "board" => Kind::Board { source: source(value), firmware: self.firmware(key)? },
            "resistor" => Kind::Resistor {
                resistance: nonzero(&at, &value)?,
                tolerance: self.tolerance(key)?,
            },
            "capacitor" => Kind::Capacitor(nonzero(&at, &value)?),
            "crystal" => Kind::Crystal(nonzero(&at, &value)?),
            "transistor" => Kind::Transistor(transistor(&at, &value)?),
            _ => Kind::Resonator {
                frequency: nonzero(&at, &value)?,
                capacitors: self.capacitors(key)?,
            },
        })
    }

    fn part(&mut self, key: &str, name: String) -> Result<Part, Error> {
        let memories = self.memory.take().unwrap_or_default();
        for (memory, path) in &memories {
            path_check(&format!("{key}.memory.{memory}"), path)?;
        }
        let params = self.param.take().unwrap_or_default();
        Ok(Part {
            name,
            firmware: self.firmware(key)?,
            contents: self.contents(key)?,
            memories,
            fuses: self.fuse.take().unwrap_or_default(),
            revision: self.revision.take(),
            params: params.into_iter().map(|(symbol, text)| (symbol, value(text))).collect(),
        })
    }

    fn firmware(&mut self, key: &str) -> Result<Option<String>, Error> {
        let firmware = self.firmware.take();
        if let Some(path) = &firmware {
            path_check(&format!("{key}.firmware"), path)?;
        }
        Ok(firmware)
    }

    fn contents(&mut self, key: &str) -> Result<Option<String>, Error> {
        let contents = self.contents.take();
        if let Some(path) = &contents {
            path_check(&format!("{key}.contents"), path)?;
        }
        Ok(contents)
    }

    fn capacitors(&mut self, key: &str) -> Result<Capacitance, Error> {
        let key = format!("{key}.capacitors");
        match self.capacitors.take() {
            Some(text) => nonzero(&key, &text),
            None => invalid(key, "a resonator needs it. One without capacitors is a crystal"),
        }
    }

    fn tolerance(&mut self, key: &str) -> Result<Option<Ratio>, Error> {
        let Some(text) = self.tolerance.take() else { return Ok(None) };
        let key = format!("{key}.tolerance");
        match quantity(&key, &text)? {
            tolerance if tolerance < Ratio::from_percent(100) => Ok(Some(tolerance)),
            tolerance => invalid(key, format!("{tolerance} is not below 100 %")),
        }
    }

    /// Refuse the keys that the component's kind has not taken.
    fn check_nothing_left(&self, key: &str) -> Result<(), Error> {
        let left = [
            ("firmware", self.firmware.is_some()),
            ("contents", self.contents.is_some()),
            ("memory", self.memory.is_some()),
            ("fuse", self.fuse.is_some()),
            ("revision", self.revision.is_some()),
            ("param", self.param.is_some()),
            ("tolerance", self.tolerance.is_some()),
            ("capacitors", self.capacitors.is_some()),
        ];
        match left.into_iter().find(|&(_, left)| left) {
            Some((name, _)) => {
                invalid(format!("{key}.{name}"), "a component of this kind does not take it")
            }
            None => Ok(()),
        }
    }
}

fn transistor(key: &str, name: &str) -> Result<Transistor, Error> {
    match name {
        "SSM3J372R" => Ok(Transistor::Ssm3j372r),
        _ => invalid(key, format!("there is no transistor {name}, only SSM3J372R")),
    }
}

fn source(board: String) -> Source {
    match board.ends_with(".toml") {
        true => Source::Path(board),
        false => Source::Name(board),
    }
}

fn value(text: String) -> Value {
    match &text[..] {
        "minimum" => Value::Preset(Param::Minimum),
        "typical" => Value::Preset(Param::Typical),
        "maximum" => Value::Preset(Param::Maximum),
        _ => Value::Own(text),
    }
}

fn path_check(key: &str, path: &str) -> Result<(), Error> {
    if path.is_empty() { invalid(key, "the path is empty") } else { Ok(()) }
}

/// Read a component's value, which may not be zero: a resistor of zero joins
/// two nets, which is not modelled, and the others do not exist.
fn nonzero<T>(key: &str, text: &str) -> Result<T, Error>
where
    T: FromStr<Err: fmt::Display> + Default + PartialEq,
{
    let value: T = quantity(key, text)?;
    if value == T::default() { invalid(key, "zero is not modelled") } else { Ok(value) }
}
