//! A part of this crate as a blueprint: what a builder that knows a part only
//! by its name builds a chip through.
//!
//! Each chip runs its boot ROM first, which loads the firmware from the flash
//! on the board. So the firmware is the flash's to hold, and the chip takes no
//! ELF files. What it does take is the image of its boot ROM, as its memory
//! `rom`, which is not part of Microsim: see [`crate::rp2040`] and
//! [`crate::rp2350`].

use std::fmt;

use microsim_core::chip::BuildError;
use microsim_core::part::{Blueprint, Item, SetupError};
use microsim_desc::Chip;
use microsim_loader::Segment;

#[cfg(feature = "rp2040")]
mod rp2040;
#[cfg(feature = "rp2350")]
mod rp2350;

/// The part `part` of `chip`, such as `"RP2040"`, as it is shipped. `chip` is
/// one of [`CHIPS`](crate::CHIPS).
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    if chip.part(part).is_none() {
        return Err(Error { message: format!("the {} has no part {part}", chip.name) });
    }
    match &chip.name[..] {
        #[cfg(feature = "rp2040")]
        "RP2040" => rp2040::blueprint(chip),
        #[cfg(feature = "rp2350")]
        "RP2350" => rp2350::blueprint(chip, part),
        name => Err(Error { message: format!("the {name} cannot be built by its name") }),
    }
}

/// The boot ROM of a chip, whose image the builder gives.
struct Rom {
    /// The name of the chip.
    chip: &'static str,
    /// The address of the boot ROM.
    start: u32,
}

impl Rom {
    /// The boot ROM of `chip`, which its description calls `name`.
    fn new(chip: &Chip, name: &'static str) -> Result<Rom, Error> {
        match chip.memories.iter().find(|memory| memory.name == "rom") {
            Some(memory) => Ok(Rom { chip: name, start: memory.start }),
            None => Err(Error { message: format!("the {name}'s description has no memory rom") }),
        }
    }

    /// The address of the memory `name`: the boot ROM is the only one to
    /// program.
    fn memory(&self, name: &str) -> Result<u32, SetupError> {
        match name {
            "rom" => Ok(self.start),
            _ => Err(SetupError::unknown(self.chip, Item::Memory, name, ["rom"])),
        }
    }

    /// The image of the boot ROM from `firmware`, which must hold that alone.
    fn image<'a>(&self, firmware: &'a [Segment]) -> Result<&'a [u8], BuildError> {
        let error = |why| Err(BuildError::Config { chip: self.chip.into(), why });
        if let Some(segment) = firmware.iter().find(|segment| segment.addr != self.start) {
            return error(format!(
                "it has no memory for firmware at 0x{:08X}: its firmware is in the flash on the \
                 board",
                segment.addr
            ));
        }
        match firmware {
            [] => error("its boot ROM's image is not given: it is the memory rom".into()),
            [rom] => Ok(&rom.data),
            _ => error("its boot ROM's image is given more than once".into()),
        }
    }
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
