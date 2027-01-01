//! What a chip is built from.

use microsim_core::chip::{BuildError, SupplyPin, Wiring};
use microsim_core::param::Parameter;
use microsim_core::part::{Item, SetupError};
use microsim_core::sim;
use microsim_loader::Segment;
use microsim_riscv::qingke::{self, Builder, Describe};
use microsim_stm32::CoreConfig;

use crate::{Description, Param, flash};

/// A chip as it is shipped, or with other options and parameters.
#[derive(Clone)]
pub struct Config(pub(crate) microsim_stm32::Config);

impl Config {
    /// The chip `device` as it is shipped.
    pub fn new(device: &'static Description) -> Config {
        Config(microsim_stm32::Config::new(device))
    }

    /// The chip with the option `name` of its option bytes at `value`, such as
    /// `("RST_MODE", 0b11)`.
    ///
    /// # Panics
    ///
    /// If the chip has no such option, or the value does not fit it.
    pub fn option(self, name: &str, value: u32) -> Config {
        Config(self.0.option(name, value))
    }

    /// The value of the option `name`.
    ///
    /// # Panics
    ///
    /// If the chip has no such option.
    pub fn option_value(&self, name: &str) -> u32 {
        self.0.option_value(name)
    }

    /// The chip with the boot loader `program` in its system memory, in place
    /// of the factory's.
    ///
    /// Its addresses are those of the system memory, from 0x1FFF_F000, or from
    /// 0, where the system memory shows while it runs. The option START_MODE,
    /// which is 1 as shipped, has the chip start in it at power-on. Firmware
    /// starts it with MODE in FLASH_STATR and a software reset.
    ///
    /// Refused if it does not fit the 1920 bytes.
    pub fn boot_loader(self, program: &[Segment]) -> Result<Config, SetupError> {
        let (base, size) = flash::SYSTEM_MEMORY;
        let mut contents = vec![0xFF; size as usize];
        for Segment { addr, data } in program {
            let first = addr.checked_sub(base).unwrap_or(*addr) as usize;
            let place = first.checked_add(data.len()).and_then(|end| contents.get_mut(first..end));
            let Some(place) = place else {
                let why = format!(
                    "the {} bytes at {addr:#x} of the boot loader are not in the system memory, \
                     which has {size} bytes from {base:#x}",
                    data.len()
                );
                return Err(SetupError::unsupported(Item::Memory, why));
            };
            place.copy_from_slice(data);
        }
        Ok(Config(self.0.system_memory(contents)))
    }

    /// The chip with the unique ID `id`, of 12 bytes.
    pub fn unique_id(self, id: &[u8]) -> Result<Config, SetupError> {
        self.0.unique_id(id).map(Config)
    }

    /// The chip running at once, without the time that the power-on reset
    /// takes.
    pub fn skip_start_up(self) -> Config {
        Config(self.0.skip_start_up())
    }

    /// The chip with the parameter `symbol` of its datasheet at `value`, which
    /// has to be within the datasheet's limits.
    pub fn param(self, symbol: &str, value: impl Parameter) -> Result<Config, SetupError> {
        self.0.param(symbol, value).map(Config)
    }

    /// The chip with the parameter `symbol` at `value`, whatever the datasheet
    /// says.
    pub fn param_force(self, symbol: &str, value: impl Parameter) -> Result<Config, SetupError> {
        self.0.param_force(symbol, value).map(Config)
    }

    /// The chip with every parameter chosen by `param`, but those chosen one by
    /// one.
    pub fn params(self, param: Param) -> Config {
        Config(self.0.params(param))
    }
}

impl From<&'static Description> for Config {
    fn from(device: &'static Description) -> Config {
        Config::new(device)
    }
}

impl Describe for Config {
    fn describe(
        self: Box<Self>,
        sim: &mut sim::Builder,
        wiring: Wiring,
    ) -> Result<Builder, BuildError> {
        if !matches!(self.0.device.core, CoreConfig::QingkeV2a) {
            return Err(self.0.other_core());
        }
        // Reference manual V1.9 figure 1-2: address 0 is an alias of the flash.
        // Table 6-1 has nothing but a dash there. The QingKe V2 manual has the
        // core start at address 0. Table 6-1 ends with number 38.
        self.0.with_core(
            sim,
            wiring,
            qingke::Config { reset_vector: 0, vectors: 39, deep_sleep: true },
        )
    }

    fn supplies(&self) -> Vec<SupplyPin> {
        self.0.device.supplies.clone()
    }
}
