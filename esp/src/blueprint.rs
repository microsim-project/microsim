//! A part of this crate as a blueprint: what a builder that knows a part only
//! by its name builds a chip through.
//!
//! The chip runs its boot ROM first, whose image is not part of Microsim. The
//! builder gives it as the chip's memory `rom`, as an ELF file or the bytes
//! themselves: see [`Config::rom`]. The firmware is in the flash, which is a
//! part of its own, so the chip takes none.

use std::fmt;

use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Item, Part, SetupError};
use microsim_core::sim::Sim;
use microsim_desc::Chip;
use microsim_loader::Segment;
use microsim_riscv::esp_rv::mcu::Hart;

use crate::esp32c3::Config;

/// The part `part` of `chip`, such as `"ESP32-C3FH4"`, as it is shipped.
/// `chip` is one of [`CHIPS`](crate::CHIPS).
pub fn blueprint(chip: &'static Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    let error = |message| Err(Error { message });
    if chip.part(part).is_none() {
        return error(format!("the {} has no part {part}", chip.name));
    }
    let Some(rom) = chip.memories.iter().find(|memory| memory.name == "rom0") else {
        return error(format!("the {}'s description has no memory rom0", chip.name));
    };
    Ok(Box::new(Esp { rom: rom.start, config: Config::new(chip).part(part) }))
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

struct Esp {
    /// The address of the boot ROM.
    rom: u32,
    /// The chip, without the image of its boot ROM.
    config: Config,
}

impl Blueprint for Esp {
    /// None: the firmware is in the flash.
    fn elf_machine(&self) -> Option<u16> {
        None
    }

    /// The eFuses, by the registers that show them: see [`Config::efuse`].
    fn fuse(&mut self, name: &str, value: u32) -> Result<(), SetupError> {
        self.config = self.config.clone().efuse(name, value)?;
        Ok(())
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

    /// The boot ROM, whose image the builder gives.
    fn memory(&self, name: &str) -> Result<u32, SetupError> {
        match name {
            "rom" => Ok(self.rom),
            _ => Err(SetupError::unknown(&self.config.device.name, Item::Memory, name, ["rom"])),
        }
    }

    /// The chip with the boot ROM's image from `firmware`, which must hold that
    /// alone.
    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError> {
        let chip = self.config.device.name.clone();
        let error = |why: String| Err(BuildError::Config { chip, why });
        let config = match firmware {
            [] => return error("its boot ROM's image is not given: it is the memory rom".into()),
            [rom] if rom.addr == self.rom => self.config.rom(&rom.data[..]),
            [segment, ..] => {
                let addr = segment.addr;
                return error(format!(
                    "it has no memory for firmware at {addr:#010x}: its firmware is in the \
                     flash on the board"
                ));
            }
        };
        part::place::<Hart>(config, reference, wiring, &[], sim)
    }
}
