//! Parts by name: what a builder that knows a part only by its ordering code
//! asks of it.

use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameter, Parameters};
use microsim_core::part::{Blueprint, Part};
use microsim_core::sim::Sim;
use microsim_loader::{LoadError, Segment};

use crate::description::Description;

/// The part that `description` describes, sold as `name`, such as
/// `"SN74HC595N"`.
pub fn blueprint(description: &'static Description, name: &str) -> Box<dyn Blueprint> {
    let parameters = Parameters::new(description.parameters);
    Box::new(Described { description, name: name.to_owned(), parameters })
}

struct Described {
    description: &'static Description,
    name: String,
    parameters: Parameters,
}

/// Every setting but the parameters is for a microcontroller.
impl Blueprint for Described {
    fn elf_machine(&self) -> Option<u16> {
        None
    }

    fn fuse(&mut self, _: &str, _: u32) -> Result<(), String> {
        Err("it has no fuses".to_owned())
    }

    fn crystal(&mut self, _: [&str; 2], _: u64) -> Result<(), String> {
        Err("a crystal: it has no oscillator".to_owned())
    }

    fn param(&mut self, symbol: &str, value: &dyn Parameter, force: bool) -> Result<(), String> {
        let parameters = self.parameters.clone();
        self.parameters = match force {
            false => parameters.param(symbol, value)?,
            true => parameters.param_force(symbol, value)?,
        };
        Ok(())
    }

    fn params(&mut self, param: Param) {
        self.parameters = self.parameters.clone().params(param);
    }

    fn memory(&self, _: &str) -> Result<u32, String> {
        Err("it has no memory".to_owned())
    }

    fn build(
        self: Box<Self>,
        reference: &str,
        wiring: Wiring,
        firmware: &[Segment],
        sim: &mut Sim,
    ) -> Result<Part, BuildError> {
        if !firmware.is_empty() {
            let why = format!("the {} has no memory for it", self.name);
            return Err(LoadError::Refused(why).into());
        }
        self.description.place(sim, reference, &self.name, &wiring, &self.parameters)
    }
}
