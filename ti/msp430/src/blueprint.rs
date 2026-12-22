//! MSP430 parts as blueprints: what a builder that knows a part only by its
//! name builds an MSP430 through.

use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Part};
use microsim_core::sim::Sim;
use microsim_desc::Chip;
use microsim_loader::{EM_MSP430, Segment};

use crate::chip::{Config, Processor};

/// The part `part` of `chip`, such as `"MSP430G2553IN20"`, as it is
/// shipped. `chip` is one of [`CHIPS`](crate::CHIPS).
pub fn blueprint(chip: &'static Chip, part: &str) -> Result<Box<dyn Blueprint>, String> {
    if chip.part(part).is_none() {
        return Err(format!("the {} has no part {part}", chip.name));
    }
    Ok(Box::new(Msp430(Config::new(chip).part(part))))
}

struct Msp430(Config);

impl Blueprint for Msp430 {
    fn elf_machine(&self) -> Option<u16> {
        Some(EM_MSP430)
    }

    /// An MSP430G2xx has no fuses: what it reads at reset is in flash.
    fn fuse(&mut self, name: &str, _: u32) -> Result<(), String> {
        Err(format!("the {} has no fuse {name}", self.0.device.name))
    }

    /// Not settled: "Low-frequency crystals often require hundreds of
    /// milliseconds to start up, depending on the crystal" (SLAU144K section
    /// 5.2.3), which a crystal given by its frequency alone does not say. One
    /// that is a part of the board does.
    fn crystal(&mut self, _: [&str; 2], _: u64) -> Result<(), String> {
        Err("a crystal by its frequency alone, which does not give its start-up time: put one \
             that does on the nets of P2.6 and P2.7"
            .into())
    }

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

    /// The flash, and the information memory, whose segment A holds the
    /// calibration constants.
    fn memory(&self, name: &str) -> Result<u32, String> {
        let memories = self.0.device.memories.iter().filter(|memory| memory.name != "ram");
        if let Some(memory) = memories.clone().find(|memory| memory.name == name) {
            return Ok(memory.start);
        }
        let names: Vec<_> = memories.map(|memory| &memory.name[..]).collect();
        Err(format!("{name} is not a memory to program: those are {}", names.join(", ")))
    }

    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError> {
        part::place::<Processor>(self.0, reference, wiring, firmware, sim)
    }
}
