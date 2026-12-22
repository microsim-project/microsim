//! STM32 parts as blueprints: what a builder that knows a part only by
//! its name builds an STM32 through.

use std::collections::BTreeMap;
use std::sync::{Mutex, PoisonError};

use microsim_arm::Cpu;
use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Part};
use microsim_core::sim::Sim;
use microsim_desc::Chip;
use microsim_loader::{EM_ARM, Segment};

use crate::hse::Hse;
use crate::lse::Lse;
use crate::{Config, Description, Error, Family};

/// The part `part` of `chip`, such as `"STM32C031F4P"`, as it is shipped.
/// `chip` is one of [`CHIPS`](crate::CHIPS).
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    blueprint_in(family(chip)?, chip, part)
}

/// The part `part` of `chip`, a chip of `family`, as it is shipped: for a
/// crate that defines a family of its own.
pub fn blueprint_in(family: Family, chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    Ok(Box::new(Stm32(Config::new(description(family, chip, part)?))))
}

/// What a chip's description files do not give: its family.
fn family(chip: &Chip) -> Result<Family, Error> {
    match &chip.name[..] {
        "STM32C031" => Ok(Family::C0),
        "STM32G071" => Ok(Family::G0),
        name => Err(Error { message: format!("the {name} is not a chip of this crate") }),
    }
}

/// The description of a part. A chip keeps its description for as long as
/// the program runs, so each part's is worked out once and kept.
fn description(family: Family, chip: &Chip, part: &str) -> Result<&'static Description, Error> {
    static PARTS: Mutex<BTreeMap<(String, String), &'static Description>> =
        Mutex::new(BTreeMap::new());
    let mut parts = PARTS.lock().unwrap_or_else(PoisonError::into_inner);
    let key = (chip.name.clone(), part.to_owned());
    if let Some(&description) = parts.get(&key) {
        return Ok(description);
    }
    let description = Description::new(family, chip, part)?;
    let description: &'static Description = Box::leak(Box::new(description));
    parts.insert(key, description);
    Ok(description)
}

struct Stm32(Config);

impl Blueprint for Stm32 {
    fn elf_machine(&self) -> Option<u16> {
        Some(EM_ARM)
    }

    /// The options are an STM32's fuses.
    fn fuse(&mut self, name: &str, value: u32) -> Result<(), String> {
        self.0.set_option(name, value)
    }

    /// An HSE crystal on the pads of the HSE oscillator's pins, with the
    /// typical start-up time, or an LSE crystal on those of the LSE's.
    /// Where both oscillators are on the same pins, as on the STM32C031, a
    /// crystal of the LSE's frequency is an LSE crystal.
    fn param(&mut self, symbol: &str, value: &dyn Parameter, force: bool) -> Result<(), String> {
        self.0 = match force {
            false => self.0.clone().param(symbol, value)?,
            true => self.0.clone().param_force(symbol, value)?,
        };
        Ok(())
    }

    fn params(&mut self, param: Param) {
        self.0 = self.0.clone().params(param);
    }

    fn crystal(&mut self, [a, b]: [&str; 2], hz: u64) -> Result<(), String> {
        let device = self.0.device;
        let on = |pins: &Option<[String; 2]>| {
            pins.as_ref().is_some_and(|[x, y]| a == x && b == y || a == y && b == x)
        };
        let (hse, lse) = (on(&device.hse_pins), on(&device.lse_pins));
        if lse && (hz == Lse::HZ || !hse) {
            if hz != Lse::HZ {
                return Err(format!("an LSE crystal of {hz} Hz, not {} Hz", Lse::HZ));
            }
            self.0 = self.0.clone().lse(Lse::TYPICAL);
            Ok(())
        } else if hse {
            let hse = Hse::of(hz);
            hse.check()?;
            self.0 = self.0.clone().hse(hse);
            Ok(())
        } else {
            Err(format!("a crystal between {a} and {b}, where no oscillator is"))
        }
    }

    fn memory(&self, name: &str) -> Result<u32, String> {
        match name {
            "flash" => Ok(self.0.device.flash.0),
            _ => Err(format!("{name} is not a memory to program: that is flash")),
        }
    }

    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError> {
        part::place::<Cpu>(self.0, reference, wiring, firmware, sim)
    }
}
