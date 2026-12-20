//! Parts: what is placed in a simulation, as a bill of materials lists it.

use std::collections::BTreeMap;

use crate::chip::NoSuchPin;
use crate::finding::ComponentId;
use crate::sim::net::NetId;
use crate::sim::{Cpu, Id};

/// A part placed in a simulation, whatever it is: a microcontroller, a
/// logic chip or a memory.
///
/// It is the outside view of the part, the same for every kind: which
/// component it is, its name, and the nets its pins are on. A part that
/// runs code also has its CPU, to ask how far it has run.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Part {
    component: ComponentId,
    name: String,
    pins: BTreeMap<String, NetId>,
    cpu: Option<Id<dyn Cpu>>,
}

impl Part {
    /// A part built in `component`, called `name`, such as `"ATmega328P"`,
    /// with its pins on the nets `pins` names.
    pub fn new(
        component: ComponentId,
        name: impl Into<String>,
        pins: BTreeMap<String, NetId>,
        cpu: Option<Id<dyn Cpu>>,
    ) -> Part {
        Part { component, name: name.into(), pins, cpu }
    }

    /// The component it was built in, which names it on the board, such as
    /// "U1".
    pub fn component(&self) -> ComponentId {
        self.component
    }

    /// The part's name, such as `"ATmega328P"`.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The net of a pin, by name, such as `"PB5"`.
    pub fn pin(&self, name: &str) -> Result<NetId, NoSuchPin> {
        self.pins.get(name).copied().ok_or_else(|| NoSuchPin {
            chip: self.name.clone(),
            pin: name.to_owned(),
            pins: self.pins.keys().cloned().collect(),
        })
    }

    /// The part's pins and their nets, by name.
    pub fn pins(&self) -> impl Iterator<Item = (&str, NetId)> {
        self.pins.iter().map(|(name, &net)| (&name[..], net))
    }

    /// Its CPU, if it runs code.
    pub fn cpu(&self) -> Option<Id<dyn Cpu>> {
        self.cpu
    }
}
