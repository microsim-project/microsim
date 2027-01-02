//! The parts of the tinyAVR 0-, 1- and 2-series as blueprints, as
//! [`crate::blueprint`] has those of the classic AVRs.

use std::collections::BTreeMap;
use std::sync::{Mutex, PoisonError};

use microsim_core::chip::{BuildError, Die, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Handle, Item, Part, SetupError};
use microsim_core::sim::Sim;
use microsim_desc::Chip;
use microsim_loader::{EM_AVR, Segment};

use super::chip::{Config, Processor};
use super::description::Description;
use super::fuses::{self, EEPROM_ADDRESS};
use crate::blueprint::fuse_clash;
use crate::error::Error;

/// The part `part` of `chip`, such as `"ATtiny1614-SSN"`, as it is shipped.
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    Ok(Box::new(Tiny { config: Config::new(device(chip, part)?), fuses: Vec::new() }))
}

/// The description of a part. A chip keeps its description for as long as the
/// program runs, so each part's is worked out once and kept.
fn device(chip: &Chip, part: &str) -> Result<&'static Description, Error> {
    static DEVICES: Mutex<BTreeMap<(String, String), &'static Description>> =
        Mutex::new(BTreeMap::new());
    let mut devices = DEVICES.lock().unwrap_or_else(PoisonError::into_inner);
    let key = (chip.name.clone(), part.to_owned());
    if let Some(&device) = devices.get(&key) {
        return Ok(device);
    }
    let device: &'static Description = Box::leak(Box::new(Description::new(chip, part)?));
    devices.insert(key, device);
    Ok(device)
}

struct Tiny {
    config: Config,
    /// The names of the fuses and fuse bytes that were set.
    fuses: Vec<String>,
}

impl Blueprint for Tiny {
    fn elf_machine(&self) -> Option<u16> {
        Some(EM_AVR)
    }

    /// The names are those of fuses and of whole fuse bytes. A byte and a fuse
    /// in it are refused together, in either order, as a board file does not
    /// say which counts.
    fn fuse(&mut self, name: &str, value: u32) -> Result<(), SetupError> {
        self.config.fuse_set(name, value)?;
        let device = self.config.device;
        let place = |name: &str| fuses::place(device, name).map(|(byte, bits)| (byte, bits.mask()));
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
            "eeprom" => Ok(EEPROM_ADDRESS),
            _ => {
                let known = ["flash", "eeprom"];
                Err(SetupError::unknown(&self.config.device.name, Item::Memory, name, known))
            }
        }
    }

    /// The part's handle is its [`Die`], for the ADC's temperature sensor.
    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError> {
        let die = Die::new(sim);
        let config = self.config.temperature(die.temperature().clone());
        let part = part::place::<Processor>(config, reference, wiring, firmware, sim)?;
        Ok(part.with_handle(Some(Handle::new(die))))
    }
}
