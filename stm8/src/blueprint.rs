//! STM8 parts as blueprints: what a builder that knows a part only by its
//! name builds an STM8 through.

use std::collections::BTreeMap;
use std::sync::{Mutex, PoisonError};

use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Item, Part, SetupError};
use microsim_core::sim::Sim;
use microsim_desc::Chip;
use microsim_loader::Segment;

use crate::chip::{Config, Processor};
use crate::description::MemoryKind;
use crate::{Description, Error};

/// The part `part` of `chip`, such as `"STM8S103F3P"`, as it is shipped.
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    Ok(Box::new(Stm8(Config::new(description(chip, part)?))))
}

/// The description of a part. A chip keeps its description for as long as
/// the program runs, so each part's is worked out once and kept.
fn description(chip: &Chip, part: &str) -> Result<&'static Description, Error> {
    static PARTS: Mutex<BTreeMap<(String, String), &'static Description>> =
        Mutex::new(BTreeMap::new());
    let mut parts = PARTS.lock().unwrap_or_else(PoisonError::into_inner);
    let key = (chip.name.clone(), part.to_owned());
    if let Some(&description) = parts.get(&key) {
        return Ok(description);
    }
    let description: &'static Description = Box::leak(Box::new(Description::new(chip, part)?));
    parts.insert(key, description);
    Ok(description)
}

struct Stm8(Config);

impl Blueprint for Stm8 {
    /// The tests' firmware is Intel HEX, and the loader knows no ELF
    /// machine for the STM8.
    fn elf_machine(&self) -> Option<u16> {
        None
    }

    /// The option bytes are a memory, which the program can write too.
    fn fuse(&mut self, name: &str, _: u32) -> Result<(), SetupError> {
        let why =
            format!("{name} is not set by name: an STM8's option bytes are its memory option");
        Err(SetupError::unsupported(Item::Fuse, why))
    }

    fn param(
        &mut self,
        symbol: &str,
        value: &dyn Parameter,
        force: bool,
    ) -> Result<(), SetupError> {
        self.0 = match force {
            false => self.0.clone().param(symbol, value)?,
            true => self.0.clone().param_force(symbol, value)?,
        };
        Ok(())
    }

    fn params(&mut self, param: Param) {
        self.0 = self.0.clone().params(param);
    }

    /// Flash, the data EEPROM and the option bytes are where the chip has
    /// them in its one address space.
    fn memory(&self, name: &str) -> Result<u32, SetupError> {
        let programmed =
            |kind| matches!(kind, MemoryKind::Flash | MemoryKind::Eeprom | MemoryKind::Option);
        let memories = self.0.device.memories.iter().filter(|m| programmed(m.kind));
        match memories.clone().find(|memory| memory.name == name) {
            Some(memory) => Ok(memory.start),
            None => {
                let known = memories.map(|memory| &memory.name[..]);
                Err(SetupError::unknown(&self.0.device.name, Item::Memory, name, known))
            }
        }
    }

    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError> {
        part::place::<Processor>(self.0, reference, wiring, firmware, sim)
    }
}
