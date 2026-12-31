//! LPC parts as blueprints: what a builder that knows a part only by its name
//! builds an LPC through.

use std::fmt;

use microsim_arm::v8m;
use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Item, Part, SetupError};
use microsim_core::sim::Sim;
use microsim_desc::{Chip, param_set};
use microsim_loader::{EM_ARM, Segment};

use crate::lpc55s69::Config;
use crate::{SECURE, boot};

/// The part `part` of `chip`, such as `"LPC55S69JBD100"`. `chip` is one of
/// [`CHIPS`](crate::CHIPS).
pub fn blueprint(chip: &'static Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    if chip.part(part).is_none() {
        return Err(Error { message: format!("the {} has no part {part}", chip.name) });
    }
    Ok(Box::new(Lpc(Config::new(chip).part(part))))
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

struct Lpc(Config);

impl Blueprint for Lpc {
    fn elf_machine(&self) -> Option<u16> {
        Some(EM_ARM)
    }

    /// An LPC has no fuses: what its boot ROM reads is in the protected flash
    /// region.
    fn fuse(&mut self, name: &str, _: u32) -> Result<(), SetupError> {
        Err(SetupError::unknown(&self.0.device.name, Item::Fuse, name, [""; 0]))
    }

    /// The description has no parameters yet, so that this always fails.
    fn param(
        &mut self,
        symbol: &str,
        value: &dyn Parameter,
        force: bool,
    ) -> Result<(), SetupError> {
        let chip = self.0.device;
        let params = &mut Default::default();
        param_set(&chip.name, &chip.parameters, &[], params, symbol, value, force)
    }

    /// There is no parameter to choose a value of.
    fn params(&mut self, _: Param) {}

    fn memory(&self, name: &str) -> Result<u32, SetupError> {
        let device = self.0.device;
        let flash = device.memories.iter().find(|memory| memory.name == "flash");
        flash
            .filter(|flash| flash.name == name)
            .map(|flash| flash.start)
            .ok_or_else(|| SetupError::unknown(&device.name, Item::Memory, name, ["flash"]))
    }

    /// The type of the image in `firmware` says whether TrustZone is enabled,
    /// as it tells the boot ROM.
    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError> {
        let flash = self.memory("flash").expect("the chip has flash");
        let disabled = word(firmware, flash + boot::TYPE).is_some_and(boot::is_trust_zone_disabled);
        let config = self.0.trust_zone(!disabled);
        part::place::<v8m::Cpu>(config, reference, wiring, firmware, sim)
    }
}

/// The word at `addr` or at its Secure alias in `firmware`, if it has all of
/// it.
fn word(firmware: &[Segment], addr: u32) -> Option<u32> {
    let byte = |addr: u32| {
        firmware.iter().rev().find_map(|segment| {
            let offset = addr.checked_sub(segment.addr & !SECURE)?;
            segment.data.get(offset as usize).copied()
        })
    };
    let bytes = [byte(addr)?, byte(addr + 1)?, byte(addr + 2)?, byte(addr + 3)?];
    Some(u32::from_le_bytes(bytes))
}
