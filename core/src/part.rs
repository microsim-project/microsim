//! Parts: what is placed in a simulation, as a bill of materials lists it.

use std::collections::BTreeMap;

use microsim_loader::Segment;

use crate::chip::{BuildError, Core, Machine, NoSuchPin, Wiring};
use crate::finding::ComponentId;
use crate::param::{Param, Parameter};
use crate::sim::net::{Crystal, Element, NetId};
use crate::sim::{Cpu, Id, Sim};

/// A part before it is placed, as its family models it: what a builder
/// that knows the part only by its name asks of the family.
///
/// A family implements it over its own configuration. What is the same
/// for every part, such as its pins, the builder has from the description.
pub trait Blueprint {
    /// The `e_machine` of the ELF files that hold its firmware, such as
    /// [`EM_AVR`](microsim_loader::EM_AVR), if it takes ELF files.
    fn elf_machine(&self) -> Option<u16>;

    /// Set the fuse or option called `name`, such as `"CKSEL"`, to `value`,
    /// in the bits as the datasheet writes them, as a programmer does.
    /// The error says why not, such as that the part has no such fuse.
    fn fuse(&mut self, name: &str, value: u32) -> Result<(), String>;

    /// Put a crystal of `hz` between the pads `pads`, such as PB6 and PB7,
    /// in either order. The part's settings decide whether it runs from
    /// it. The error says why not, such as that no oscillator of the part
    /// is on those pads.
    fn crystal(&mut self, pads: [&str; 2], hz: u64) -> Result<(), String>;

    /// Set the parameter `symbol` of the part's datasheet, such as
    /// `"tRSTTEMPO"`, to `value`: one of the datasheet's values, or a value
    /// of its own, which has to be within the datasheet's limits unless
    /// `force`. The error says why not, such as that the part has no such
    /// parameter. See [`crate::param`].
    fn param(&mut self, symbol: &str, value: &dyn Parameter, force: bool) -> Result<(), String>;

    /// Choose which of its datasheet's values each parameter takes that is
    /// not set by itself, in place of the simulation's choice.
    fn params(&mut self, param: Param);

    /// The address at which a segment loads into the start of the memory
    /// called `name`, such as `"eeprom"`, as the part's description names
    /// its memories. The error says why not, such as that the part has no
    /// such memory, or that it is not one a programmer writes.
    fn memory(&self, name: &str) -> Result<u32, String>;

    /// Place the part in `sim` as the component `reference`, such as
    /// "U1", wired as `wiring` says, with `firmware` in its memory.
    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError>;
}

/// Place a chip built from `config`, as [`Blueprint::build`] asks: what a
/// family's blueprint does once it has its configuration.
pub fn place<C: Core>(
    config: impl Into<C::Config>,
    reference: &str,
    wiring: Wiring,
    firmware: &[Segment],
    sim: &mut Sim,
) -> Result<Part, BuildError> {
    Machine::<C>::builder(reference, config).wiring(wiring).load(firmware).build_part(sim)
}

/// Place `crystal` between the pins `pins` of `part`, as a component named
/// after it, such as "U1's crystal": what a family's blueprint does with a
/// crystal that [`Blueprint::crystal`] gave it.
pub fn place_crystal(
    sim: &mut Sim,
    part: &Part,
    pins: [&str; 2],
    crystal: Crystal,
) -> Result<(), NoSuchPin> {
    let ends = [part.pin(pins[0])?, part.pin(pins[1])?];
    let reference = format!("{}'s crystal", sim.component(part.component()).reference);
    sim.build_component(reference, None).add_element(Element::Crystal { ends, crystal });
    Ok(())
}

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
