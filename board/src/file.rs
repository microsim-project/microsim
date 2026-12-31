//! Board files: TOML files that describe a board by its components and what
//! connects them. `FORMAT.md` in this crate's folder defines every key.
//!
//! [`File::parse`] reads one file into plain data with nothing of a
//! simulation in it. It checks what the file says by itself, and refuses what
//! it cannot be sure of:
//!
//! - A key that the format does not have, or that the kind of component does
//!   not take.
//! - A component that is of no kind, or of several.
//! - A pin that is on a pin of a component that the file does not have.
//! - A net with only one connection, as it is most often a misspelt name.
//! - Supplies that form a loop.
//!
//! What takes the parts or the other files to know is checked when the board is
//! built, such as whether a part has a pin or a board's file exists. [`load`]
//! reads a file to build its board.
//!
//! ```
//! use microsim_board::file::{File, Kind, On};
//!
//! let file = File::parse(
//!     r#"
//!     name = "divider"
//!
//!     [pin]
//!     IN = "IN"
//!     OUT = "OUT"
//!     GND = "GND"
//!
//!     [component.R1]
//!     resistor = "10 kohm"
//!     pin = { 1 = "IN", 2 = "OUT" }
//!
//!     [component.R2]
//!     resistor = "20 kohm"
//!     pin = { 1 = "OUT", 2 = "GND" }
//!     "#,
//! )?;
//! let r1 = &file.components["R1"];
//! assert!(matches!(r1.kind, Kind::Resistor { .. }));
//! assert_eq!(r1.pins["2"], On::Net("OUT".into()));
//! # Ok::<(), microsim_board::file::Error>(())
//! ```

use std::collections::BTreeMap;
use std::fmt;
use std::str::FromStr;

use microsim_core::param::Param;
use microsim_core::units::{Capacitance, Frequency, Ratio, Resistance, Voltage};

mod join;
mod load;
mod nets;
mod raw;
mod tree;

pub use load::{Board, Loader, load};

/// A board as its file describes it.
#[derive(Clone, Debug, PartialEq)]
pub struct File {
    /// Such as `"arduino-uno-r3"`.
    pub name: String,
    /// Where the firmware goes that is given for the board, if it takes any.
    pub firmware: Option<Firmware>,
    /// The supplies, by the net that each holds.
    pub supplies: BTreeMap<String, Supply>,
    /// The board's own pins, by name, each with what it is on.
    pub pins: BTreeMap<String, On>,
    /// The components, by their references.
    pub components: BTreeMap<String, Component>,
    /// The findings that the board has by design.
    pub allowed: Allowed,
}

/// The findings that a board has by design, which stop no run.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub struct Allowed {
    /// Where an input may be read while nothing holds its level, such as a data
    /// line that floats while its bus is idle.
    pub floating_inputs: Vec<On>,
}

/// Where the firmware goes that is given for a board.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Firmware {
    /// The component that takes it.
    pub component: String,
    /// The address at which the chip that runs the firmware sees the
    /// component, if that is another one, as a flash.
    pub address: Option<u32>,
}

/// A supply, which holds a net at a voltage above another.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Supply {
    pub voltage: Voltage,
    /// The net that the voltage is above.
    pub reference: String,
}

/// A component on a board.
#[derive(Clone, Debug, PartialEq)]
pub struct Component {
    pub kind: Kind,
    /// What its pins are on, by the names that the file gives them. A pin that
    /// is not here is unconnected.
    pub pins: BTreeMap<String, On>,
}

/// What a component is.
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum Kind {
    Part(Part),
    /// Another board.
    Board {
        source: Source,
        /// The path of the firmware that is given for it.
        firmware: Option<String>,
    },
    Resistor {
        resistance: Resistance,
        /// None for an exact one.
        tolerance: Option<Ratio>,
    },
    Capacitor(Capacitance),
    /// A crystal, or a ceramic resonator without capacitors in it.
    Crystal(Frequency),
    /// A ceramic resonator with its load capacitors in it.
    Resonator {
        frequency: Frequency,
        /// What there is from either end of it to the pin 2.
        capacitors: Capacitance,
    },
    Transistor(Transistor),
}

/// A transistor, by its part number.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum Transistor {
    /// Toshiba's P-channel MOSFET, with its gate on the pin 1, its source on 2
    /// and its drain on 3. See [`ssm3j372r`](microsim_parts::discrete::ssm3j372r).
    Ssm3j372r,
}

/// A part, with what the file sets of it.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Part {
    /// Its ordering code, such as `"ATmega328P-PU"`.
    pub name: String,
    /// The path of its firmware.
    pub firmware: Option<String>,
    /// The path of what it holds, if it is a memory.
    pub contents: Option<String>,
    /// The paths of the contents of its memories, by the memories' names.
    pub memories: BTreeMap<String, String>,
    pub fuses: BTreeMap<String, u32>,
    /// Its silicon revision.
    pub revision: Option<String>,
    /// The parameters of its datasheet that the file sets, by symbol.
    pub params: BTreeMap<String, Value>,
}

/// What a parameter is set to.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Value {
    /// One of the datasheet's values.
    Preset(Param),
    /// A value of its own, such as `"70 ms"`. Its quantity is the parameter's,
    /// which only the part knows.
    Own(String),
}

/// Where a board that is a component comes from.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Source {
    /// The name of a board that Microsim has.
    Name(String),
    /// The path of a board file.
    Path(String),
}

/// What a pin is on.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum On {
    /// A net of the file.
    Net(String),
    /// A pin of a component of the file. For a component that is a board, the
    /// pin is one of the board's own, such as `"D7"`, or one of a component
    /// inside it, such as `"U1.PD7"`.
    Pin { component: String, pin: String },
}

/// Why a board file cannot be read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error {
    /// The key it is about, such as `"component.U1.pin.VCC"`, or `"UNO:
    /// component.U1.pin.VCC"` in the file of a board inside the one that is
    /// loaded. Empty if the message says where in the file it is.
    pub key: String,
    pub message: String,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match &self.key[..] {
            "" => f.write_str(&self.message),
            key => write!(f, "{key}: {}", self.message),
        }
    }
}

impl std::error::Error for Error {}

fn invalid<T>(key: impl Into<String>, message: impl Into<String>) -> Result<T, Error> {
    Err(Error { key: key.into(), message: message.into() })
}

impl FromStr for File {
    type Err = Error;

    fn from_str(text: &str) -> Result<File, Error> {
        File::parse(text)
    }
}

impl File {
    /// Read a board file from its text.
    pub fn parse(text: &str) -> Result<File, Error> {
        let raw: raw::File = toml::from_str(text).map_err(|error| Error {
            key: String::new(),
            message: error.to_string().trim_end().into(),
        })?;
        let mut components = BTreeMap::new();
        for (reference, component) in raw.component {
            let key = format!("component.{reference}");
            name_check(&key, &reference)?;
            components.insert(reference, component.check(&key)?);
        }
        let mut supplies = BTreeMap::new();
        for (net, supply) in raw.power {
            let key = format!("power.{net}");
            name_check(&key, &net)?;
            name_check(&format!("{key}.reference"), &supply.reference)?;
            let voltage = quantity(&format!("{key}.voltage"), &supply.voltage)?;
            if voltage <= Voltage::default() {
                let why = "a supply holds its net above the reference, not at it or below";
                return invalid(format!("{key}.voltage"), why);
            }
            supplies.insert(net, Supply { voltage, reference: supply.reference });
        }
        for name in raw.pin.keys() {
            name_check(&format!("pin.{name}"), name)?;
        }
        let pins = wiring("pin", raw.pin)?;
        let firmware = raw
            .firmware
            .map(|raw::Firmware { component, address }| Firmware { component, address });
        let floating_inputs = raw.allow.floating_inputs.into_iter();
        let floating_inputs = floating_inputs.map(|at| on("allow.floating-inputs", at));
        let allowed = Allowed { floating_inputs: floating_inputs.collect::<Result<_, _>>()? };
        let file = File { name: raw.name, firmware, supplies, pins, components, allowed };
        file.check()?;
        Ok(file)
    }

    /// Check that what the file names fits together.
    fn check(&self) -> Result<(), Error> {
        if self.name.is_empty() {
            return invalid("name", "it is empty");
        }
        self.firmware_check()?;
        for (key, on) in self.wires() {
            self.check_on(&key, on)?;
        }
        for on in &self.allowed.floating_inputs {
            self.check_on("allow.floating-inputs", on)?;
        }
        nets::check(self)
    }

    fn firmware_check(&self) -> Result<(), Error> {
        let Some(Firmware { component, address }) = &self.firmware else { return Ok(()) };
        let key = "firmware.component";
        match self.components.get(component).map(|component| &component.kind) {
            None => invalid(key, format!("the board has no component {component}")),
            Some(Kind::Part(_)) => Ok(()),
            Some(Kind::Board { .. }) if address.is_none() => Ok(()),
            Some(Kind::Board { .. }) => invalid(
                "firmware.address",
                format!("{component} is a board, which has its own address for its firmware"),
            ),
            Some(_) => invalid(key, format!("{component} takes no firmware")),
        }
    }

    /// Every pin of the file with what it is on: the board's and then its
    /// components', each with its key.
    fn wires(&self) -> impl Iterator<Item = (String, &On)> {
        let own = self.pins.iter().map(|(pin, on)| (format!("pin.{pin}"), on));
        own.chain(self.components.iter().flat_map(|(reference, component)| {
            let key = move |pin| format!("component.{reference}.pin.{pin}");
            component.pins.iter().map(move |(pin, on)| (key(pin), on))
        }))
    }

    /// Check that a pin at `key` can be on `on`.
    fn check_on(&self, key: &str, on: &On) -> Result<(), Error> {
        let On::Pin { component, pin } = on else { return Ok(()) };
        let Some(Component { kind, .. }) = self.components.get(component) else {
            return invalid(key, format!("the board has no component {component}"));
        };
        if format!("component.{component}.pin.{pin}") == key {
            return invalid(key, "the pin is on itself");
        }
        match kind.pins() {
            Some(pins) if !pins.contains(&&pin[..]) => {
                let pins = list(pins);
                invalid(key, format!("{component} has no pin {pin}: its pins are {pins}"))
            }
            _ => Ok(()),
        }
    }
}

impl Kind {
    /// The pins of a component whose kind fixes them.
    fn pins(&self) -> Option<&'static [&'static str]> {
        match self {
            Kind::Resistor { .. } | Kind::Capacitor(_) | Kind::Crystal(_) => Some(&["1", "2"]),
            Kind::Resonator { .. } | Kind::Transistor(_) => Some(&["1", "2", "3"]),
            Kind::Part(_) | Kind::Board { .. } => None,
        }
    }
}

/// `names`, of which there are several, as a sentence lists them.
fn list(names: &[&str]) -> String {
    let (last, others) = names.split_last().expect("there are names to list");
    format!("{} and {last}", others.join(", "))
}

/// Refuse a name of a net, of a component or of a board's pin that a pin could
/// not be put on.
fn name_check(key: &str, name: &str) -> Result<(), Error> {
    match name {
        "" => invalid(key, "the name is empty"),
        name if name.contains('.') => {
            invalid(key, format!("the name {name} has a full stop, which separates names"))
        }
        _ => Ok(()),
    }
}

/// Read what each pin of `pins` is on.
fn wiring(key: &str, pins: BTreeMap<String, String>) -> Result<BTreeMap<String, On>, Error> {
    let wire = |(pin, to): (String, String)| match &pin[..] {
        "" => invalid(key, "a pin's name is empty"),
        _ => on(&format!("{key}.{pin}"), to).map(|on| (pin, on)),
    };
    pins.into_iter().map(wire).collect()
}

/// Read the name of a net or of a pin.
fn on(key: &str, name: String) -> Result<On, Error> {
    match name.split_once('.') {
        None if name.is_empty() => invalid(key, "the net's name is empty"),
        None => Ok(On::Net(name)),
        Some((component, pin)) if !component.is_empty() && !pin.is_empty() => {
            Ok(On::Pin { component: component.into(), pin: pin.into() })
        }
        Some(_) => invalid(key, format!("{name} is no pin of a component, such as U1.PB5")),
    }
}

/// Read a quantity from a number and a unit.
fn quantity<T: FromStr<Err: fmt::Display>>(key: &str, text: &str) -> Result<T, Error> {
    text.parse().map_err(|error: T::Err| Error { key: key.into(), message: error.to_string() })
}

#[cfg(test)]
mod tests;
