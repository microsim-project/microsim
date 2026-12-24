//! MSP430 parts as blueprints: what a builder that knows a part only by its
//! name builds an MSP430 through.

use std::fmt;

use microsim_core::chip::{BuildError, Core, Die, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{self, Blueprint, Handle, Item, Part, SetupError};
use microsim_core::sim::{Quantity, Sim};
use microsim_desc::Chip;
use microsim_loader::{EM_MSP430, Segment};

use crate::{chip, fr2xx};

/// The part `part` of `chip`, such as `"MSP430G2553IN20"`, as it is
/// shipped. `chip` is one of [`CHIPS`](crate::CHIPS).
pub fn blueprint(chip: &'static Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    if chip.part(part).is_none() {
        return Err(Error { message: format!("the {} has no part {part}", chip.name) });
    }
    Ok(match family(chip)? {
        Family::X2xx => Box::new(Msp430(chip::Config::new(chip).part(part))),
        Family::Fr2xx => Box::new(Msp430(fr2xx::chip::Config::new(chip).part(part))),
    })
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

/// The families of this crate, each with a builder of its own.
enum Family {
    /// The MSP430x2xx, SLAU144K: [`chip::Config`].
    X2xx,
    /// The MSP430FR4xx and MSP430FR2xx, SLAU445I: [`fr2xx::chip::Config`].
    Fr2xx,
}

/// What a chip's description files do not give: its family.
fn family(chip: &Chip) -> Result<Family, Error> {
    match &chip.name[..] {
        "MSP430G2553" => Ok(Family::X2xx),
        "MSP430FR2433" => Ok(Family::Fr2xx),
        name => Err(Error { message: format!("the {name} is not a chip of this crate") }),
    }
}

/// A family's builder, as a blueprint takes it.
trait Builder: Clone + Sized {
    /// The chip it builds.
    type Core: Core<Config = Self>;
    fn device(&self) -> &'static Chip;
    fn param(self, symbol: &str, value: &dyn Parameter) -> Result<Self, SetupError>;
    fn param_force(self, symbol: &str, value: &dyn Parameter) -> Result<Self, SetupError>;
    fn params(self, param: Param) -> Self;
    fn temperature(self, celsius: Quantity<f64>) -> Self;
}

impl Builder for chip::Config {
    type Core = chip::Processor;

    fn device(&self) -> &'static Chip {
        self.device
    }

    fn param(self, symbol: &str, value: &dyn Parameter) -> Result<Self, SetupError> {
        self.param(symbol, value)
    }

    fn param_force(self, symbol: &str, value: &dyn Parameter) -> Result<Self, SetupError> {
        self.param_force(symbol, value)
    }

    fn params(self, param: Param) -> Self {
        self.params(param)
    }

    fn temperature(self, celsius: Quantity<f64>) -> Self {
        self.temperature(celsius)
    }
}

impl Builder for fr2xx::chip::Config {
    type Core = fr2xx::chip::Processor;

    fn device(&self) -> &'static Chip {
        self.device
    }

    fn param(self, symbol: &str, value: &dyn Parameter) -> Result<Self, SetupError> {
        self.param(symbol, value)
    }

    fn param_force(self, symbol: &str, value: &dyn Parameter) -> Result<Self, SetupError> {
        self.param_force(symbol, value)
    }

    fn params(self, param: Param) -> Self {
        self.params(param)
    }

    fn temperature(self, celsius: Quantity<f64>) -> Self {
        self.temperature(celsius)
    }
}

struct Msp430<B>(B);

impl<B: Builder> Blueprint for Msp430<B> {
    fn elf_machine(&self) -> Option<u16> {
        Some(EM_MSP430)
    }

    /// An MSP430 has no fuses: what it reads at reset is in its flash or
    /// FRAM.
    fn fuse(&mut self, name: &str, _: u32) -> Result<(), SetupError> {
        Err(SetupError::unknown(&self.0.device().name, Item::Fuse, name, [""; 0]))
    }

    fn param(
        &mut self,
        symbol: &str,
        value: &dyn Parameter,
        force: bool,
    ) -> Result<(), SetupError> {
        self.0 = match force {
            false => self.0.clone().param(symbol, value)?,
            true => self.0.clone().param_force(symbol, value)?,
        };
        Ok(())
    }

    fn params(&mut self, param: Param) {
        self.0 = self.0.clone().params(param);
    }

    /// Every memory but the RAM: the flash or FRAM, and the information
    /// memory, which holds an MSP430G2xx's calibration constants.
    fn memory(&self, name: &str) -> Result<u32, SetupError> {
        let memories = self.0.device().memories.iter().filter(|memory| memory.name != "ram");
        if let Some(memory) = memories.clone().find(|memory| memory.name == name) {
            return Ok(memory.start);
        }
        let known = memories.map(|memory| &memory.name[..]);
        Err(SetupError::unknown(&self.0.device().name, Item::Memory, name, known))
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
        let config = self.0.temperature(die.temperature().clone());
        let part = part::place::<B::Core>(config, reference, wiring, firmware, sim)?;
        Ok(part.with_handle(Some(Handle::new(die))))
    }
}
