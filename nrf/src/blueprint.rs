//! nRF parts as blueprints: what a builder that knows a part only by its name
//! builds an nRF through.

use std::fmt;

use microsim_arm::v7m;
use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Item, Part, SetupError};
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

    /// The model has no parameters of the datasheet yet.
    fn param(&mut self, symbol: &str, _: &dyn Parameter, _: bool) -> Result<(), SetupError> {
        Err(SetupError::unknown(&self.0.device.name, Item::Parameter, symbol, [""; 0]))
    }

    fn params(&mut self, _: Param) {}

    fn memory(&self, name: &str) -> Result<u32, SetupError> {
        let device = self.0.device;
        let flash = device.memories.iter().find(|memory| name == "flash" && memory.name == name);
        flash
            .map(|flash| flash.start)
            .ok_or_else(|| SetupError::unknown(&device.name, Item::Memory, name, ["flash"]))
    }

    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError> {
        part::place::<v7m::Cpu>(self.0, reference, wiring, firmware, sim)
    }
}
