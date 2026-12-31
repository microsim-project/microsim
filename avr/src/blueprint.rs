//! AVR parts as blueprints: what a builder that knows a part only by its
//! name builds an AVR chip through.

use std::collections::BTreeMap;
use std::sync::{Mutex, PoisonError};

use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Item, Part, SetupError};
use microsim_core::sim::Sim;
use microsim_desc::{Chip, Core};
use microsim_loader::{EM_AVR, Segment};

use crate::chip::Config;
use crate::device::{Device, Error};
use crate::eeprom::ELF_ADDRESS;
use crate::xt::description::INSTRUCTION_SET;
use crate::{Cpu, fuses, xt};

/// The part `part` of `chip`, such as `"ATmega328P-PU"`, as it is shipped.
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    if let Core::Avr(core) = &chip.core
        && core.instruction_set == INSTRUCTION_SET
    {
        return xt::blueprint::blueprint(chip, part);
    }
    Ok(Box::new(Avr { config: Config::new(device(chip, part)?), fuses: Vec::new() }))
}

/// The device of a part. A chip keeps its device for as long as the
/// program runs, so each part's is worked out once and kept.
fn device(chip: &Chip, part: &str) -> Result<&'static Device, Error> {
    static DEVICES: Mutex<BTreeMap<(String, String), &'static Device>> =
        Mutex::new(BTreeMap::new());
    let mut devices = DEVICES.lock().unwrap_or_else(PoisonError::into_inner);
    let key = (chip.name.clone(), part.to_owned());
    if let Some(&device) = devices.get(&key) {
        return Ok(device);
    }
    let device: &'static Device = Box::leak(Box::new(Device::new(chip, part)?));
    devices.insert(key, device);
    Ok(device)
}

/// Refuse to set the fuse or fuse byte `name` too if it has bits in common with
/// another of those `set`, which `place` finds.
pub(crate) fn fuse_clash(
    set: &[String],
    name: &str,
    place: impl Fn(&str) -> Option<(usize, u32)>,
) -> Result<(), SetupError> {
    let place = |name: &str| place(name).expect("it was set");
    let (index, mask) = place(name);
    let shares = |other: &&String| {
        let (at, bits) = place(other);
        *other != name && at == index && bits & mask != 0
    };
    if let Some(other) = set.iter().find(shares) {
        let why = format!("{name} and {other} have bits in common: only one can be set");
        return Err(SetupError::unsupported(Item::Fuse, why));
    }
    Ok(())
}

struct Avr {
    config: Config,
    /// The names of the fuses and fuse bytes that were set.
    fuses: Vec<String>,
}

impl Blueprint for Avr {
    fn elf_machine(&self) -> Option<u16> {
        Some(EM_AVR)
    }

    /// The names are those of fuses and of whole fuse bytes. A byte and a fuse
    /// in it are refused together, in either order, as a board file does not
    /// say which counts.
    fn fuse(&mut self, name: &str, value: u32) -> Result<(), SetupError> {
        self.config.fuse_bits_set(name, value)?;
        let device = self.config.device;
        let place =
            |name: &str| fuses::place(device, name).map(|(byte, bits)| (byte, bits.mask().into()));
        fuse_clash(&self.fuses, name, place)?;
        self.fuses.push(name.to_owned());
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

    /// Flash, and the EEPROM where avr-gcc links its `.eeprom` section.
    fn memory(&self, name: &str) -> Result<u32, SetupError> {
        match name {
            "flash" => Ok(0),
            "eeprom" => Ok(ELF_ADDRESS),
            _ => {
                let known = ["flash", "eeprom"];
                Err(SetupError::unknown(&self.config.device.name, Item::Memory, name, known))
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
        part::place::<Cpu>(self.config, reference, wiring, firmware, sim)
    }
}
