//! Parts: what is placed in a simulation, as a bill of materials lists it.

mod document;
mod setup;

use std::any::{Any, type_name};
use std::collections::BTreeMap;
use std::fmt;
use std::sync::Arc;

pub use document::Document;
use microsim_loader::Segment;
pub use setup::{Item, SetupError};

use crate::chip::{BuildError, Core, Machine, NoSuchPad, Wiring};
use crate::finding::ComponentId;
use crate::param::{Param, Parameter};
use crate::sim::net::NetId;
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
    fn fuse(&mut self, name: &str, value: u32) -> Result<(), SetupError>;

    /// Have the part be of the silicon revision `name`, such as `"B"`, in place
    /// of the one that its description is of. The error says why not, such as
    /// that the description does not list it.
    ///
    /// A family without revisions in its descriptions refuses every one.
    fn revision(&mut self, _: &str) -> Result<(), SetupError> {
        Err(SetupError::unsupported(Item::Revision, "its description lists no silicon revisions"))
    }

    /// Set the parameter `symbol` of the part's datasheet, such as
    /// `"tRSTTEMPO"`, to `value`: one of the datasheet's values, or a value
    /// of its own, which has to be within the datasheet's limits unless
    /// `force`. The error says why not, such as that the part has no such
    /// parameter. See [`crate::param`].
    fn param(&mut self, symbol: &str, value: &dyn Parameter, force: bool)
    -> Result<(), SetupError>;

    /// Choose which of its datasheet's values each parameter takes that is
    /// not set by itself, in place of the simulation's choice.
    fn params(&mut self, param: Param);

    /// The address at which a segment loads into the start of the memory
    /// called `name`, such as `"eeprom"`, as the part's description names
    /// its memories. The error says why not, such as that the part has no
    /// such memory, or that it is not one a programmer writes.
    fn memory(&self, name: &str) -> Result<u32, SetupError>;

    /// Have the part hold `bytes` from the start, as a memory does that was
    /// programmed before it went on the board. The error says why not, such
    /// as that it holds another number of bytes.
    ///
    /// A microcontroller has no contents but its firmware and its
    /// [memories](Blueprint::memory), so that is what a family says unless it
    /// has parts with contents.
    fn contents(&mut self, _: &[u8]) -> Result<(), SetupError> {
        Err(SetupError::unsupported(
            Item::Contents,
            "its memories take firmware, or data by the memory's name",
        ))
    }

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
    Machine::<C>::builder(reference, config).wiring(wiring).load(firmware).part_build(sim)
}

/// A part placed in a simulation, whatever it is: a microcontroller, a
/// logic chip or a memory.
///
/// It is the outside view of the part, the same for every kind: which
/// component it is, its name, and the nets its pads are on. A part that
/// runs code also has its CPU, to ask how far it has run. One that holds more
/// than its pins show, such as a memory, has a [`Part::handle`].
#[derive(Clone, Debug)]
pub struct Part {
    component: ComponentId,
    name: String,
    pads: BTreeMap<String, NetId>,
    cpu: Option<Id<dyn Cpu>>,
    handle: Option<Handle>,
}

impl Part {
    /// A part built in `component`, called `name`, such as
    /// `"ATmega328P-PU"`, with its pads on the nets `pads` names.
    pub fn new(
        component: ComponentId,
        name: impl Into<String>,
        pads: BTreeMap<String, NetId>,
        cpu: Option<Id<dyn Cpu>>,
    ) -> Part {
        Part { component, name: name.into(), pads, cpu, handle: None }
    }

    /// The part with `handle`, for a test to look into it.
    #[must_use]
    pub fn with_handle(self, handle: Option<Handle>) -> Part {
        Part { handle, ..self }
    }

    /// The component it was built in, which names it on the board, such as
    /// "U1".
    pub fn component(&self) -> ComponentId {
        self.component
    }

    /// The part's name as its description spells it, such as
    /// `"ATmega328P-PU"`: the ordering code, not only the chip.
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The net of a pad, by name, such as `"PB5"`.
    pub fn pad(&self, name: &str) -> Result<NetId, NoSuchPad> {
        self.pads.get(name).copied().ok_or_else(|| NoSuchPad {
            chip: self.name.clone(),
            pad: name.to_owned(),
            pads: self.pads.keys().cloned().collect(),
        })
    }

    /// The part's pads and their nets, by name.
    pub fn pads(&self) -> impl Iterator<Item = (&str, NetId)> {
        self.pads.iter().map(|(name, &net)| (&name[..], net))
    }

    /// Its CPU, if it runs code.
    pub fn cpu(&self) -> Option<Id<dyn Cpu>> {
        self.cpu
    }

    /// The part's handle, which reaches what its pins do not show, such as the
    /// bytes that an EEPROM holds.
    ///
    /// `T` is the type that the part's module has for it, such as
    /// `at28c16::Eeprom`.
    pub fn handle<T: Any>(&self) -> Result<&T, NoSuchHandle> {
        let has = self.handle.as_ref();
        has.and_then(|handle| handle.value.downcast_ref()).ok_or_else(|| NoSuchHandle {
            part: self.name.clone(),
            asked: type_name::<T>(),
            has: has.map(|handle| handle.name),
        })
    }
}

/// What a test has of a part to reach what its pins do not show, of a type
/// that the part's module chooses. See [`Part::handle`].
#[derive(Clone)]
pub struct Handle {
    value: Arc<dyn Any + Send + Sync>,
    /// The name of its type, for errors.
    name: &'static str,
}

impl Handle {
    pub fn new<T: Any + Send + Sync>(value: T) -> Handle {
        Handle { value: Arc::new(value), name: type_name::<T>() }
    }
}

impl fmt::Debug for Handle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_tuple("Handle").field(&self.name).finish()
    }
}

/// A part was asked for a handle of a type that it does not have.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct NoSuchHandle {
    /// The part's name.
    pub part: String,
    /// The type asked for.
    pub asked: &'static str,
    /// The type of the handle it has, if it has one.
    pub has: Option<&'static str>,
}

impl fmt::Display for NoSuchHandle {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let NoSuchHandle { part, asked, has } = self;
        match has {
            Some(has) => write!(f, "the handle of the {part} is a {has}, not a {asked}"),
            None => write!(f, "the {part} has no handle: a test sees only its pins"),
        }
    }
}

impl std::error::Error for NoSuchHandle {}

#[cfg(test)]
mod tests {
    use super::*;

    /// A family that leaves to the trait what it may.
    struct Plain;

    impl Blueprint for Plain {
        fn elf_machine(&self) -> Option<u16> {
            None
        }

        fn fuse(&mut self, _: &str, _: u32) -> Result<(), SetupError> {
            Ok(())
        }

        fn param(&mut self, _: &str, _: &dyn Parameter, _: bool) -> Result<(), SetupError> {
            Ok(())
        }

        fn params(&mut self, _: Param) {}

        fn memory(&self, _: &str) -> Result<u32, SetupError> {
            Ok(0)
        }

        fn build(
            self: Box<Self>,
            _: &str,
            _: Wiring,
            _: &[Segment],
            _: &mut Sim,
        ) -> Result<Part, BuildError> {
            unreachable!("never built")
        }
    }

    #[test]
    fn a_family_without_revisions_refuses_every_one() {
        let error = Plain.revision("B").unwrap_err();
        assert_eq!(error.to_string(), "its description lists no silicon revisions");
    }

    #[test]
    fn a_family_without_contents_refuses_them() {
        let error = Plain.contents(&[0xFF]).unwrap_err();
        assert_eq!(error.to_string(), "its memories take firmware, or data by the memory's name");
    }

    #[test]
    fn a_handle_shows_the_type_it_holds() {
        assert_eq!(format!("{:?}", Handle::new(7_u8)), "Handle(\"u8\")");
    }

    #[test]
    fn a_part_gives_its_handle_only_as_the_type_it_is() {
        let mut sim = Sim::new();
        let component = sim.component_add("U1", None);
        let plain = Part::new(component, "SN74HC595N", BTreeMap::new(), None);
        let error = plain.handle::<u8>().unwrap_err();
        assert_eq!(error.to_string(), "the SN74HC595N has no handle: a test sees only its pins");

        let part = plain.with_handle(Some(Handle::new(7_u8)));
        assert_eq!(part.handle::<u8>(), Ok(&7));
        assert_eq!(
            part.handle::<u16>().unwrap_err().to_string(),
            "the handle of the SN74HC595N is a u8, not a u16"
        );
    }
}
