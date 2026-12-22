//! STM8 parts as blueprints: what a builder that knows a part only by its
//! name builds an STM8 through.

use std::collections::BTreeMap;
use std::sync::{Mutex, PoisonError};

use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Part};
use microsim_core::sim::Sim;
use microsim_core::sim::net::{Crystal, Element};
use microsim_core::units::Frequency;
use microsim_desc::{Chip, Pad};
use microsim_loader::Segment;

use crate::chip::{Config, Processor};
use crate::description::MemoryKind;
use crate::{Description, Error};

/// The part `part` of `chip`, such as `"STM8S103F3P"`, as it is shipped.
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    let config = Config::new(description(chip, part)?);
    let pad = |signal| {
        let carries = |pad: &&Pad| pad.functions.iter().any(|function| function.signal == signal);
        chip.pads.iter().find(carries).map(|pad| pad.name.clone())
    };
    Ok(Box::new(Stm8 { config, oscillator: pad("OSCIN").zip(pad("OSCOUT")), crystal: None }))
}

/// The description of a part. A chip keeps its description for as long as
/// the program runs, so each part's is worked out once and kept.
fn description(chip: &Chip, part: &str) -> Result<&'static Description, Error> {
    static PARTS: Mutex<BTreeMap<(String, String), &'static Description>> =
        Mutex::new(BTreeMap::new());
    let mut parts = PARTS.lock().unwrap_or_else(PoisonError::into_inner);
    let key = (chip.name.clone(), part.to_owned());
    if let Some(&description) = parts.get(&key) {
        return Ok(description);
    }
    let description: &'static Description = Box::leak(Box::new(Description::new(chip, part)?));
    parts.insert(key, description);
    Ok(description)
}

struct Stm8 {
    config: Config,
    /// The pads that carry OSCIN and OSCOUT, if the chip has them.
    oscillator: Option<(String, String)>,
    /// The crystal to place between them.
    crystal: Option<Crystal>,
}

impl Blueprint for Stm8 {
    /// The tests' firmware is Intel HEX, and the loader knows no ELF
    /// machine for the STM8.
    fn elf_machine(&self) -> Option<u16> {
        None
    }

    /// The option bytes are a memory, which the program can write too.
    fn fuse(&mut self, name: &str, _: u32) -> Result<(), String> {
        Err(format!("{name} is not set by name: an STM8's option bytes are its memory option"))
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

    /// The HSE crystal, which is placed with the part, between OSCIN and
    /// OSCOUT. The HSE faults as it starts if the datasheet does not allow the
    /// frequency.
    fn crystal(&mut self, [a, b]: [&str; 2], hz: u64) -> Result<(), String> {
        let Some((oscin, oscout)) = &self.oscillator else {
            return Err("a crystal: the chip has no OSCIN and OSCOUT".into());
        };
        if !(a == oscin && b == oscout || a == oscout && b == oscin) {
            return Err(format!(
                "a crystal between {a} and {b}: OSCIN and OSCOUT are on {oscin} and {oscout}"
            ));
        }
        if hz == 0 {
            return Err("a crystal of 0 Hz".into());
        }
        self.crystal = Some(Crystal::new(Frequency::from_hz(hz)));
        Ok(())
    }

    /// Flash, the data EEPROM and the option bytes are where the chip has
    /// them in its one address space.
    fn memory(&self, name: &str) -> Result<u32, String> {
        let programmed =
            |kind| matches!(kind, MemoryKind::Flash | MemoryKind::Eeprom | MemoryKind::Option);
        let mut memories = self.config.device.memories.iter().filter(|m| programmed(m.kind));
        match memories.clone().find(|memory| memory.name == name) {
            Some(memory) => Ok(memory.start),
            None => {
                let names: Vec<&str> = memories.by_ref().map(|memory| &memory.name[..]).collect();
                Err(format!("{name} is not a memory to program: those are {}", names.join(", ")))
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
        let part = part::place::<Processor>(self.config, reference, wiring, firmware, sim)?;
        if let (Some(crystal), Some((oscin, oscout))) = (self.crystal, &self.oscillator) {
            let ends = [part.pin(oscin)?, part.pin(oscout)?];
            let mut component = sim.build_component(format!("{reference}'s crystal"), None);
            component.add_element(Element::Crystal { ends, crystal });
        }
        Ok(part)
    }
}
