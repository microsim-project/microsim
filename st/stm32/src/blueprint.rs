//! STM32 parts as blueprints: what a builder that knows a part only by
//! its name builds an STM32 through.

use std::collections::BTreeMap;
use std::sync::{Mutex, PoisonError};

use microsim_arm::Cpu;
use microsim_chipdesc::Chip;
use microsim_core::chip::{BuildError, Wiring};
use microsim_core::part::{self, Blueprint, Part};
use microsim_core::sim::Sim;
use microsim_loader::{EM_ARM, Segment};

use crate::{Config, Datasheet, Description, Error, Family, stm32c031, stm32g071};

/// The part `part` of `chip`, such as `"STM32C031F4P"`, as it is shipped.
/// `chip` is one of [`CHIPS`](crate::CHIPS).
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    Ok(Box::new(Stm32(Config::new(description(chip, part)?))))
}

/// What a chip's description files do not give: its family and what its
/// datasheet says.
fn beside(chip: &Chip) -> Result<(Family, Datasheet), Error> {
    match &chip.name[..] {
        "STM32C031" => Ok((Family::C0, stm32c031::DATASHEET)),
        "STM32G071" => Ok((Family::G0, stm32g071::DATASHEET)),
        name => Err(Error { message: format!("the {name} is not a chip of this crate") }),
    }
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
    let (family, datasheet) = beside(chip)?;
    let description = Description::new(family, chip, part, datasheet)?;
    let description: &'static Description = Box::leak(Box::new(description));
    parts.insert(key, description);
    Ok(description)
}

struct Stm32(Config);

impl Blueprint for Stm32 {
    fn elf_machine(&self) -> Option<u16> {
        Some(EM_ARM)
    }

    /// The options are an STM32's fuses.
    fn fuse(&mut self, name: &str, value: u32) -> Result<(), String> {
        self.0.set_option(name, value)
    }

    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError> {
        part::place::<Cpu>(self.0, reference, wiring, firmware, sim)
    }
}
