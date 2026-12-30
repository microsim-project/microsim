//! nRF parts as blueprints: what a builder that knows a part only by its name
//! builds an nRF through.

use std::fmt;

use microsim_arm::v7m;
use microsim_core::chip::{BuildError, Die, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Handle, Item, Part, SetupError};
use microsim_core::sim::Sim;
use microsim_desc::Chip;
use microsim_loader::{EM_ARM, Segment};

use crate::nrf52840::Config;

/// The part `part` of `chip`, such as `"nRF52840-QIAA-F"`, as it is shipped.
/// `chip` is one of [`CHIPS`](crate::CHIPS).
pub fn blueprint(chip: &'static Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    if chip.part(part).is_none() {
        return Err(Error { message: format!("the {} has no part {part}", chip.name) });
    }
    Ok(Box::new(Nrf(Config::new(chip).part(part))))
}

/// Why a part of this crate cannot be built by its name.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error {
    pub message: String,
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for Error {}

struct Nrf(Config);

impl Blueprint for Nrf {
    fn elf_machine(&self) -> Option<u16> {
        Some(EM_ARM)
    }

    /// An nRF has no fuses: what it reads at reset is in its UICR.
    fn fuse(&mut self, name: &str, _: u32) -> Result<(), SetupError> {
        Err(SetupError::unknown(&self.0.device.name, Item::Fuse, name, [""; 0]))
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

    fn memory(&self, name: &str) -> Result<u32, SetupError> {
        let device = self.0.device;
        let memories = device.memories.iter().map(|memory| (&memory.name[..], memory.start));
        let uicr = device.peripherals.iter().filter(|peripheral| peripheral.kind == "uicr");
        let uicr = uicr.filter_map(|uicr| Some(("uicr", uicr.base?)));
        let flash = memories.filter(|&(name, _)| name == "flash");
        let found = flash.chain(uicr).find(|&(found, _)| found == name);
        found
            .map(|(_, start)| start)
            .ok_or_else(|| SetupError::unknown(&device.name, Item::Memory, name, ["flash", "uicr"]))
    }

    /// The part's handle is its [`Die`], for the temperature sensor.
    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError> {
        let die = Die::new(sim);
        let config = self.0.temperature(die.temperature().clone());
        let part = part::place::<v7m::Cpu>(config, reference, wiring, firmware, sim)?;
        Ok(part.with_handle(Some(Handle::new(die))))
    }
}
