//! The RP2350 as a blueprint, with its first Hazard3 core.

use microsim_core::chip::{BuildError, Die, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Handle, Item, Part, SetupError};
use microsim_core::sim::Sim;
use microsim_desc::Chip;
use microsim_loader::Segment;
use microsim_riscv::hazard3::mcu::Hart;

use super::{Error, Rom};
use crate::rp2350::{Config, device};

/// The part `part` of the RP2350, which `chip` describes, as it is shipped.
pub(super) fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    Ok(Box::new(Rp2350 {
        rom: Rom::new(chip, "RP2350")?,
        config: Config::new(device(), &[]).part(part),
    }))
}

struct Rp2350 {
    rom: Rom,
    /// The chip, without the image of its boot ROM.
    config: Config,
}

impl Blueprint for Rp2350 {
    /// None: the firmware is in the flash on the board.
    fn elf_machine(&self) -> Option<u16> {
        None
    }

    /// The OTP cannot be programmed: it has no model for that.
    fn fuse(&mut self, name: &str, _: u32) -> Result<(), SetupError> {
        Err(SetupError::unknown("RP2350", Item::Fuse, name, [""; 0]))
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

    /// Without one, the chip is of the revision that its boot ROM is of.
    fn revision(&mut self, name: &str) -> Result<(), SetupError> {
        self.config = self.config.clone().revision(name)?;
        Ok(())
    }

    /// The boot ROM, whose image the builder gives.
    fn memory(&self, name: &str) -> Result<u32, SetupError> {
        self.rom.memory(name)
    }

    /// The chip with the boot ROM's image from `firmware`, which must hold
    /// that alone. The part's handle is its [`Die`].
    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError> {
        let rom = self.rom.image(firmware)?;
        let die = Die::new(sim);
        let config = self.config.with_rom(rom).temperature(die.temperature().clone());
        let part = part::place::<Hart>(config, reference, wiring, &[], sim)?;
        Ok(part.with_handle(Some(Handle::new(die))))
    }
}
