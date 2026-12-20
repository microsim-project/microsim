//! AVR parts as blueprints: what a builder that knows a part only by its
//! name builds an AVR chip through.

use std::collections::BTreeMap;
use std::sync::{Mutex, PoisonError};

use microsim_chipdesc::{Chip, Pad};
use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Part};
use microsim_core::sim::Sim;
use microsim_loader::{EM_AVR, Segment};

use crate::Cpu;
use crate::device::{Device, Error};
use crate::eeprom::ELF_ADDRESS;
use crate::mega::Config;

/// The part `part` of `chip`, such as `"ATmega328P-PU"`, as it is shipped.
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    let config = Config::new(device(chip, part)?);
    let pad = |signal| {
        let carries = |pad: &&Pad| pad.functions.iter().any(|function| function.signal == signal);
        chip.pads.iter().find(carries).map(|pad| pad.name.clone())
    };
    Ok(Box::new(Avr { config, xtal: pad("XTAL1").zip(pad("XTAL2")) }))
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

struct Avr {
    config: Config,
    /// The pads that carry XTAL1 and XTAL2, if the chip has them.
    xtal: Option<(String, String)>,
}

impl Blueprint for Avr {
    fn elf_machine(&self) -> Option<u16> {
        Some(EM_AVR)
    }

    fn fuse(&mut self, name: &str, value: u32) -> Result<(), String> {
        let Ok(value) = u8::try_from(value) else {
            return Err(format!("fuse {name} is in a byte, too small for {value:#x}"));
        };
        self.config.set_fuse(name, value)
    }

    /// The model takes no parameters yet: its start-up time-out is typical,
    /// as [`Config::skip_start_up`] says.
    fn param(&mut self, symbol: &str, _: &dyn Parameter, _: bool) -> Result<(), String> {
        Err(format!("the {} has no parameter {symbol}", self.config.device.name))
    }

    /// The model takes no parameters, so there is nothing to choose.
    fn params(&mut self, _: Param) {}

    /// A crystal or a ceramic resonator between XTAL1 and XTAL2.
    fn crystal(&mut self, [a, b]: [&str; 2], hz: u64) -> Result<(), String> {
        let Some((xtal1, xtal2)) = &self.xtal else {
            return Err("a crystal: the chip has no XTAL1 and XTAL2".into());
        };
        if !(a == xtal1 && b == xtal2 || a == xtal2 && b == xtal1) {
            return Err(format!(
                "a crystal between {a} and {b}: XTAL1 and XTAL2 are on {xtal1} and {xtal2}"
            ));
        }
        self.config = self.config.clone().crystal(hz);
        Ok(())
    }

    /// Flash, and the EEPROM where avr-gcc links its `.eeprom` section.
    fn memory(&self, name: &str) -> Result<u32, String> {
        match name {
            "flash" => Ok(0),
            "eeprom" => Ok(ELF_ADDRESS),
            _ => Err(format!("{name} is not a memory to program: those are flash and eeprom")),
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
