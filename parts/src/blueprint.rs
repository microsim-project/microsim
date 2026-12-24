//! Parts by name: what a builder that knows a part only by its ordering code
//! asks of it.

use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameter, Parameters};
use microsim_core::part::{Blueprint, Item, Part, SetupError};
use microsim_core::sim::Sim;
use microsim_loader::{LoadError, Segment};

use crate::description::Description;

/// The part that `description` describes, sold as `name`, such as
/// `"SN74HC595N"`.
pub fn blueprint(description: &'static Description, name: &str) -> Box<dyn Blueprint> {
    let columns = description.columns.iter();
    let parameters =
        columns.map(|column| Ok(Parameters::new(description.parameters(column)))).collect();
    Box::new(Described { description, name: name.to_owned(), parameters, contents: None })
}

struct Described {
    description: &'static Description,
    name: String,
    /// The parameters as they are chosen, for each of the description's
    /// columns, or why that column cannot have them. Which column it is shows
    /// only when the part is built, with its supply.
    parameters: Vec<Result<Parameters, SetupError>>,
    contents: Option<Vec<u8>>,
}

/// Every setting but the parameters and the contents is for a microcontroller.
impl Blueprint for Described {
    fn elf_machine(&self) -> Option<u16> {
        None
    }

    fn fuse(&mut self, _: &str, _: u32) -> Result<(), SetupError> {
        Err(SetupError::unsupported(Item::Fuse, "it has no fuses"))
    }

    fn param(
        &mut self,
        symbol: &str,
        value: &dyn Parameter,
        force: bool,
    ) -> Result<(), SetupError> {
        for parameters in &mut self.parameters {
            if let Ok(chosen) = parameters.clone() {
                *parameters = match force {
                    false => chosen.param(symbol, value),
                    true => chosen.param_force(symbol, value),
                };
            }
        }
        match self.parameters.iter().all(Result::is_err) {
            true => self.parameters[0].clone().map(|_| ()),
            false => Ok(()),
        }
    }

    fn params(&mut self, param: Param) {
        for parameters in &mut self.parameters {
            *parameters = parameters.clone().map(|chosen| chosen.params(param));
        }
    }

    fn memory(&self, _: &str) -> Result<u32, SetupError> {
        Err(SetupError::unsupported(Item::Memory, "it has no memory"))
    }

    fn contents(&mut self, contents: &[u8]) -> Result<(), SetupError> {
        let Some(holds) = self.description.contents else {
            return Err(SetupError::unsupported(Item::Contents, "it has no contents"));
        };
        holds.check(contents)?;
        self.contents = Some(contents.to_vec());
        Ok(())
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
        let column = self.description.column(reference, &wiring, sim)?;
        let mut columns = self.description.columns.iter().zip(self.parameters);
        let chosen = columns.find(|(other, _)| other.from == column.from);
        let (_, parameters) = chosen.expect("each column has its parameters");
        let refused = |why| BuildError::Config {
            chip: self.name.clone(),
            why: format!("at its supply, {why}"),
        };
        let parameters = parameters.map_err(refused)?;
        let contents = self.contents.as_deref();
        self.description.place(sim, reference, &self.name, &wiring, &parameters, contents)
    }
}
