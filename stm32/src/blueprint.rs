//! STM32 parts as blueprints: what a builder that knows a part only by
//! its name builds an STM32 through.

use std::collections::BTreeMap;
use std::sync::{Mutex, PoisonError};

#[cfg(feature = "armv6m")]
use microsim_arm::Cpu;
#[cfg(any(feature = "stm32f3", feature = "stm32f4"))]
use microsim_arm::v7m;
#[cfg(feature = "stm32u5")]
use microsim_arm::v8m;
use microsim_core::chip::{BuildError, Die, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{Blueprint, Handle, Item, Part, SetupError};
use microsim_core::sim::Sim;
use microsim_desc::Chip;
use microsim_loader::{EM_ARM, Segment};

use crate::{Config, Description, Error, Family};

/// The part `part` of `chip`, such as `"STM32C031F4P"`, as it is shipped.
/// `chip` is one of [`CHIPS`](crate::CHIPS).
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    let (family, place) = family(chip)?;
    blueprint_with(family, chip, part, EM_ARM, place)
}

/// The part `part` of `chip`, a chip of `family`, as it is shipped: for a
/// crate that defines a family of its own.
#[cfg(feature = "armv6m")]
#[doc(hidden)]
pub fn blueprint_in(family: Family, chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    blueprint_with(family, chip, part, EM_ARM, microsim_core::part::place::<Cpu>)
}

/// `blueprint_in` for a family with another core than an ARMv6-M one: ELF
/// files for it are for the machine `elf_machine`, and `place` places the part.
#[doc(hidden)]
pub fn blueprint_with(
    family: Family,
    chip: &Chip,
    part: &str,
    elf_machine: u16,
    place: Place,
) -> Result<Box<dyn Blueprint>, Error> {
    let config = Config::new(description(family, chip, part)?);
    Ok(Box::new(Stm32 { config, elf_machine, place }))
}

/// Places a part in a simulation, as [`place`](microsim_core::part::place) does.
#[doc(hidden)]
pub type Place = fn(Config, &str, Wiring, &[Segment], &mut Sim) -> Result<Part, BuildError>;

/// What a chip's description files do not give: its family, and what places it
/// with its core.
fn family(chip: &Chip) -> Result<(Family, Place), Error> {
    match &chip.name[..] {
        #[cfg(feature = "stm32c0")]
        "STM32C031" => Ok((Family::C0, microsim_core::part::place::<Cpu>)),
        #[cfg(feature = "stm32f3")]
        "STM32F303xE" => Ok((Family::F3, microsim_core::part::place::<v7m::Cpu>)),
        #[cfg(feature = "stm32f4")]
        "STM32F411xE" => Ok((Family::F4, microsim_core::part::place::<v7m::Cpu>)),
        #[cfg(feature = "stm32g0")]
        "STM32G071" => Ok((Family::G0, microsim_core::part::place::<Cpu>)),
        #[cfg(feature = "stm32u5")]
        "STM32U535" | "STM32U545" | "STM32U575" | "STM32U585" | "STM32U595" | "STM32U599"
        | "STM32U5A5" | "STM32U5A9" => Ok((Family::U5, microsim_core::part::place::<v8m::Cpu>)),
        name => Err(Error { message: format!("the {name} is not a chip of this crate") }),
    }
}

/// The description of a part. A chip keeps its description for as long as
/// the program runs, so each part's is worked out once and kept.
fn description(family: Family, chip: &Chip, part: &str) -> Result<&'static Description, Error> {
    static PARTS: Mutex<BTreeMap<(String, String), &'static Description>> =
        Mutex::new(BTreeMap::new());
    let mut parts = PARTS.lock().unwrap_or_else(PoisonError::into_inner);
    let key = (chip.name.clone(), part.to_owned());
    if let Some(&description) = parts.get(&key) {
        return Ok(description);
    }
    let description = Description::new(family, chip, part)?;
    let description: &'static Description = Box::leak(Box::new(description));
    parts.insert(key, description);
    Ok(description)
}

struct Stm32 {
    config: Config,
    elf_machine: u16,
    place: Place,
}

impl Blueprint for Stm32 {
    fn elf_machine(&self) -> Option<u16> {
        Some(self.elf_machine)
    }

    /// The options are an STM32's fuses.
    fn fuse(&mut self, name: &str, value: u32) -> Result<(), SetupError> {
        self.config.option_set(name, value)
    }

    fn revision(&mut self, name: &str) -> Result<(), SetupError> {
        self.config = self.config.clone().revision(name)?;
        Ok(())
    }

    fn param(
        &mut self,
        symbol: &str,
        value: &dyn Parameter,
        force: bool,
    ) -> Result<(), SetupError> {
        self.config = match force {
            false => self.config.clone().param(symbol, value)?,
            true => self.config.clone().param_force(symbol, value)?,
        };
        Ok(())
    }

    fn params(&mut self, param: Param) {
        self.config = self.config.clone().params(param);
    }

    fn memory(&self, name: &str) -> Result<u32, SetupError> {
        match name {
            "flash" => Ok(self.config.device.flash.0),
            _ => Err(SetupError::unknown(&self.config.device.name, Item::Memory, name, ["flash"])),
        }
    }

    /// The part's handle is its [`Die`], in a family whose models measure its
    /// temperature.
    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError> {
        if !self.config.device.family.temperature_sensor {
            return (self.place)(self.config, reference, wiring, firmware, sim);
        }
        let die = Die::new(sim);
        let config = self.config.temperature(die.temperature().clone());
        let part = (self.place)(config, reference, wiring, firmware, sim)?;
        Ok(part.with_handle(Some(Handle::new(die))))
    }
}
