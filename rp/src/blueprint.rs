//! The RP2040 as a blueprint: what a builder that knows a part only by its
//! name builds an RP2040 through.
//!
//! The chip runs its boot ROM first, which loads the firmware from the
//! flash on the board. So the firmware is the flash's to hold, and the chip
//! takes no ELF files. What it does take is the image of its boot ROM, as
//! its memory `rom`, which is not part of Microsim: see [`crate::rp2040`].

use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Part};
use microsim_core::sim::Sim;
use microsim_desc::Chip;
use microsim_loader::Segment;

use crate::rp2040::{Config, device};

/// The part `part` of `chip`, `"RP2040"`, as it is shipped. `chip` is one
/// of [`CHIPS`](crate::CHIPS).
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, String> {
    if chip.part(part).is_none() {
        return Err(format!("the {} has no part {part}", chip.name));
    }
    let Some(rom) = chip.memories.iter().find(|memory| memory.name == "rom") else {
        return Err(format!("the {}'s description has no memory rom", chip.name));
    };
    Ok(Box::new(Rp2040 { rom: rom.start, config: Config::new(device(), &[]) }))
}

struct Rp2040 {
    /// The address of the boot ROM.
    rom: u32,
    /// The chip, without the image of its boot ROM.
    config: Config,
}

fn error<T>(why: String) -> Result<T, BuildError> {
    Err(BuildError::Config { chip: "RP2040".into(), why })
}

impl Blueprint for Rp2040 {
    /// None: the firmware is in the flash on the board.
    fn elf_machine(&self) -> Option<u16> {
        None
    }

    /// The RP2040 has no fuses.
    fn fuse(&mut self, name: &str, _: u32) -> Result<(), String> {
        Err(format!("the RP2040 has no fuse {name}"))
    }

    fn param(&mut self, symbol: &str, value: &dyn Parameter, force: bool) -> Result<(), String> {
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
    fn memory(&self, name: &str) -> Result<u32, String> {
        match name {
            "rom" => Ok(self.rom),
            _ => Err(format!("{name} is not a memory to program: that is rom, the boot ROM")),
        }
    }

    /// The chip with the boot ROM's image from `firmware`, which must hold
    /// that alone.
    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError> {
        if let Some(segment) = firmware.iter().find(|segment| segment.addr != self.rom) {
            return error(format!(
                "it has no memory for firmware at 0x{:08X}: its firmware is in the flash on the \
                 board",
                segment.addr
            ));
        }
        let rom = match firmware {
            [] => return error("its boot ROM's image is not given: it is the memory rom".into()),
            [rom] => &rom.data,
            _ => return error("its boot ROM's image is given more than once".into()),
        };
        let config = self.config.with_rom(rom);
        part::place::<microsim_arm::Cpu>(config, reference, wiring, &[], sim)
    }
}
