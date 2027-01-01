//! Building a part by its name, as a bill of materials has it.

use std::fmt;

use microsim_core::chip::{BuildError, Wiring};
use microsim_core::param::{Param, Parameter};
use microsim_core::part::{Blueprint, Part, SetupError};
use microsim_core::sim::Sim;
use microsim_core::sim::net::{NetId, Rails};
use microsim_desc::{Chip, Package};
use microsim_loader::{LoadError, Segment, elf_parse};

use crate::registry::{self, Listing, NoSuchPart, Source};

/// Start building the part called `name`, in any case: its ordering code
/// as the [`registry`] has it, such as `"ATmega328P-PU"` or `"SN74HC595N"`,
/// which fixes its package.
///
/// The part is as it is shipped, with every pin on a net of its own, until
/// the builder says otherwise.
///
/// ```
/// # #[cfg(feature = "avr-classic")]
/// # fn main() -> Result<(), microsim_registry::PartError> {
/// use microsim_core::sim::Sim;
///
/// let mut sim = Sim::new();
/// let rails = sim.supply_add("VCC", "GND", 5.0);
/// let led = sim.net_add("LED");
/// let u1 = microsim_registry::part("ATmega328P-PU")?
///     .pad("PB5", led)?
///     .rails(rails)
///     .fuse("CKDIV8", 1)?
///     .build("U1", &mut sim)?;
/// assert_eq!(u1.pad("PB5"), Ok(led));
/// # Ok(())
/// # }
/// # #[cfg(not(feature = "avr-classic"))]
/// # fn main() {}
/// ```
pub fn part(name: &str) -> Result<PartBuilder, PartError> {
    let listing = registry::find(name)?;
    let blueprint = blueprint(listing)?;
    let (wiring, firmware) = (Wiring::default(), Vec::new());
    Ok(PartBuilder { listing, package: listing.pinout, blueprint, wiring, firmware })
}

/// The part as its family models it.
fn blueprint(listing: &Listing) -> Result<Box<dyn Blueprint>, PartError> {
    match listing.source {
        Source::Chip(chip) => chip_blueprint(listing, chip),
        #[cfg(feature = "parts")]
        Source::Part(description) => {
            Ok(microsim_parts::blueprint::blueprint(description, listing.name()))
        }
    }
}

/// A part of `chip` as its family models it.
fn chip_blueprint(listing: &Listing, chip: &'static Chip) -> Result<Box<dyn Blueprint>, PartError> {
    let not_buildable = |why: String| PartError::NotBuildable { part: listing.name().into(), why };
    match listing.family {
        #[cfg(any(feature = "avr-classic", feature = "avr-xt"))]
        registry::Family::Avr => microsim_avr::blueprint::blueprint(chip, listing.name())
            .map_err(|error| not_buildable(error.to_string())),
        #[cfg(any(
            feature = "stm32c0",
            feature = "stm32f3",
            feature = "stm32f4",
            feature = "stm32g0",
            feature = "stm32u5"
        ))]
        registry::Family::Stm32 => microsim_stm32::blueprint::blueprint(chip, listing.name())
            .map_err(|error| not_buildable(error.to_string())),
        #[cfg(feature = "py32")]
        registry::Family::Py32 => microsim_py32::blueprint::blueprint(chip, listing.name())
            .map_err(|error| not_buildable(error.to_string())),
        #[cfg(feature = "ch32")]
        registry::Family::Ch32 => microsim_ch32::blueprint::blueprint(chip, listing.name())
            .map_err(|error| not_buildable(error.to_string())),
        #[cfg(feature = "stm8")]
        registry::Family::Stm8 => microsim_stm8::blueprint::blueprint(chip, listing.name())
            .map_err(|error| not_buildable(error.to_string())),
        #[cfg(feature = "msp430")]
        registry::Family::Msp430 => microsim_msp430::blueprint::blueprint(chip, listing.name())
            .map_err(|error| not_buildable(error.to_string())),
        #[cfg(any(feature = "rp2040", feature = "rp2350"))]
        registry::Family::Rp => microsim_rp::blueprint::blueprint(chip, listing.name())
            .map_err(|error| not_buildable(error.to_string())),
        #[cfg(feature = "lpc")]
        registry::Family::Lpc => microsim_lpc::blueprint::blueprint(chip, listing.name())
            .map_err(|error| not_buildable(error.to_string())),
        #[cfg(feature = "nrf")]
        registry::Family::Nrf => microsim_nrf::blueprint::blueprint(chip, listing.name())
            .map_err(|error| not_buildable(error.to_string())),
        #[cfg(feature = "esp32c3")]
        registry::Family::Esp => microsim_esp::blueprint::blueprint(chip, listing.name())
            .map_err(|error| not_buildable(error.to_string())),
        registry::Family::Parts => unreachable!("only a chip has a chip's description"),
        #[cfg(not(all(
            any(feature = "avr-classic", feature = "avr-xt"),
            any(
                feature = "stm32c0",
                feature = "stm32f3",
                feature = "stm32f4",
                feature = "stm32g0",
                feature = "stm32u5"
            ),
            feature = "py32",
            feature = "ch32",
            feature = "stm8",
            feature = "msp430",
            any(feature = "rp2040", feature = "rp2350"),
            feature = "nrf",
            feature = "lpc",
            feature = "esp32c3"
        )))]
        family => Err(not_buildable(format!(
            "nothing builds a {} ({family:?}) by its name yet",
            chip.name
        ))),
    }
}

/// Builds a part and places it in a simulation. Made with [`part`].
///
/// Each method checks what it is given against the part's description, and
/// fails at once if the part has no such thing.
pub struct PartBuilder {
    listing: &'static Listing,
    package: &'static Package,
    blueprint: Box<dyn Blueprint>,
    wiring: Wiring,
    firmware: Vec<Segment>,
}

impl fmt::Debug for PartBuilder {
    /// The part and how it is wired, without the bytes of its firmware.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("PartBuilder")
            .field("name", &self.name())
            .field("package", &self.package())
            .field("wiring", &self.wiring)
            .finish_non_exhaustive()
    }
}

impl PartBuilder {
    /// The part's name as its description spells it, such as
    /// `"ATmega328P-PU"`.
    pub fn name(&self) -> &'static str {
        self.listing.name()
    }

    /// The name of the part's package, such as `"28P3"`.
    pub fn package(&self) -> &'static str {
        &self.package.name
    }

    /// The package's pins that carry pads, by name, such as `"19"` or a
    /// grid array's `"A1"`, each with its pads. A pin with several pads has
    /// them bonded together.
    pub fn pins(&self) -> impl Iterator<Item = (&'static str, &'static [String])> {
        self.package.pins.iter().map(|(pin, pads)| (&pin[..], &pads[..]))
    }

    /// Put the pad called `pad`, such as `"PB5"`, on a net of the board.
    /// The part must have the pad on a pin of its package, and not on
    /// another net already.
    pub fn pad(mut self, pad: &str, net: NetId) -> Result<Self, PartError> {
        self.has_pad(pad)?;
        self.connect(pad, net)?;
        Ok(self)
    }

    /// Refuse a pad that is on no pin of the package.
    fn has_pad(&self, pad: &str) -> Result<(), PartError> {
        if self.pins().any(|(_, pads)| pads.iter().any(|name| name == pad)) {
            return Ok(());
        }
        let pads = self.pins().flat_map(|(_, pads)| pads.iter().cloned()).collect();
        Err(PartError::NoSuchPad { part: self.name().into(), pad: pad.into(), pads })
    }

    /// Put pin `pin` of the package, such as `"19"`, on a net of the board,
    /// as a netlist has it: with every pad the pin carries, or as the
    /// supply pin it is. A pin that the datasheet leaves unconnected may be
    /// on a net, which does nothing.
    pub fn pin(mut self, pin: &str, net: NetId) -> Result<Self, PartError> {
        if let Some(pads) = self.package.pin(pin) {
            for pad in pads {
                self.connect(pad, net)?;
            }
        } else if self.package.supplies.iter().any(|(name, _)| name == pin) {
            if self.wiring.supplies.insert(pin.to_owned(), net).is_some_and(|other| other != net) {
                return Err(PartError::Supplied { part: self.name().into(), pin: pin.into() });
            }
        } else if !self.package.unconnected.iter().any(|name| name == pin) {
            let (part, package) = (self.name().into(), self.package().into());
            return Err(PartError::NoSuchPin { part, package, pin: pin.into() });
        }
        Ok(self)
    }

    fn connect(&mut self, pad: &str, net: NetId) -> Result<(), PartError> {
        match self.wiring.pads.insert(pad.to_owned(), net) {
            Some(other) if other != net => {
                Err(PartError::Connected { part: self.name().into(), pad: pad.into() })
            }
            _ => Ok(()),
        }
    }

    /// Power the part from `rails`: each supply pin that [`PartBuilder::pin`]
    /// put on no net is on them, a supply on the positive and a ground on
    /// the ground. Building the part fails if a supply or a ground is on no
    /// net, as nothing powers a part unless the board does.
    #[must_use]
    pub fn rails(mut self, rails: Rails) -> Self {
        self.wiring.rails = Some(rails);
        self
    }

    /// Set the fuse called `name`, such as `"CKSEL"`, to `value`, in the
    /// bits as the datasheet writes them, as a programmer does. An STM32's
    /// options are its fuses.
    ///
    /// An AVR also takes a whole fuse byte by its name, `"LOW"`, `"HIGH"` or
    /// `"EXTENDED"`, as avrdude does, but not together with a fuse in it.
    pub fn fuse(mut self, name: &str, value: u32) -> Result<Self, PartError> {
        match self.blueprint.fuse(name, value) {
            Ok(()) => Ok(self),
            Err(error) => Err(PartError::Fuse { part: self.name().into(), error }),
        }
    }

    /// Have the part be of the silicon revision `name`, as it is marked, such
    /// as `"Y"`. That decides which errata it has, and how it identifies itself
    /// to firmware. The part's description lists the revisions there are.
    ///
    /// Without it, the part is of the revision that its description is of.
    pub fn revision(mut self, name: &str) -> Result<Self, PartError> {
        match self.blueprint.revision(name) {
            Ok(()) => Ok(self),
            Err(error) => Err(PartError::Revision { part: self.name().into(), error }),
        }
    }

    /// Set the parameter `symbol` of the part's datasheet, such as
    /// `"tRSTTEMPO"`, to `value`: one of the datasheet's values, such as
    /// [`Param::Maximum`], or a value of its own, such as `"312 us"` or
    /// [`Time::from_us(312)`](microsim_core::sim::Time::from_us), as measured
    /// on hardware. A value of its own has to be within the datasheet's
    /// limits, and of the parameter's quantity.
    ///
    /// Without it, the parameter takes the value that [`PartBuilder::params`]
    /// chooses, or else the simulation: see [`microsim_core::param`].
    pub fn param(self, symbol: &str, value: impl Parameter) -> Result<Self, PartError> {
        self.param_set(symbol, &value, false)
    }

    /// Set the parameter `symbol` as [`PartBuilder::param`] does, but to a
    /// value outside the datasheet's limits too, as of a part out of its
    /// specification.
    pub fn param_force(self, symbol: &str, value: impl Parameter) -> Result<Self, PartError> {
        self.param_set(symbol, &value, true)
    }

    /// Choose which of its datasheet's values each parameter of the part
    /// takes that [`PartBuilder::param`] does not set, in place of the
    /// simulation's choice.
    #[must_use]
    pub fn params(mut self, param: Param) -> Self {
        self.blueprint.params(param);
        self
    }

    fn param_set(
        mut self,
        symbol: &str,
        value: &dyn Parameter,
        force: bool,
    ) -> Result<Self, PartError> {
        match self.blueprint.param(symbol, value, force) {
            Ok(()) => Ok(self),
            Err(error) => Err(PartError::Param { part: self.name().into(), error }),
        }
    }

    /// Put the firmware of the ELF file `elf` into the part's memory. The
    /// file must be for the part's architecture.
    pub fn firmware(self, elf: &[u8]) -> Result<Self, PartError> {
        let part = || self.name().to_owned();
        let Some(machine) = self.blueprint.elf_machine() else {
            let error = LoadError::Refused("the part takes no ELF files".into());
            return Err(PartError::Firmware { part: part(), error });
        };
        match elf_parse(elf, machine) {
            Ok(segments) => Ok(self.segments(&segments)),
            Err(error) => Err(PartError::Firmware { part: part(), error }),
        }
    }

    /// Put `segments` into the part's memory, each at its address: firmware
    /// that is not an ELF file, such as Intel HEX that
    /// [`ihex_parse`](microsim_loader::ihex_parse) has read. Building the part
    /// fails if its memory does not take them.
    #[must_use]
    pub fn segments(mut self, segments: &[Segment]) -> Self {
        self.firmware.extend_from_slice(segments);
        self
    }

    /// Put `data` into the memory called `name`, from its start, as a
    /// programmer does: a memory as the part's description names it, such
    /// as `"eeprom"`. Building the part fails if the data does not fit.
    pub fn memory(mut self, name: &str, data: &[u8]) -> Result<Self, PartError> {
        match self.blueprint.memory(name) {
            Ok(addr) => {
                self.firmware.push(Segment { addr, data: data.to_vec() });
                Ok(self)
            }
            Err(error) => Err(PartError::Memory { part: self.name().into(), error }),
        }
    }

    /// Have the part hold `bytes` from the start, as a memory does that was
    /// programmed before it went on the board, such as an EEPROM. There have to
    /// be as many bytes as it holds. A memory of 16-bit words has the low byte
    /// of each first.
    ///
    /// Without it, a memory holds what its datasheet says it is shipped with.
    /// Building the part fails if the datasheet does not say. A
    /// microcontroller takes [`PartBuilder::firmware`] and
    /// [`PartBuilder::memory`] instead.
    pub fn contents(mut self, bytes: &[u8]) -> Result<Self, PartError> {
        match self.blueprint.contents(bytes) {
            Ok(()) => Ok(self),
            Err(error) => Err(PartError::Memory { part: self.name().into(), error }),
        }
    }

    /// Build the part and place it in `sim` as the component `reference`,
    /// such as "U1", which its faults and findings name. It starts at the
    /// simulation's time.
    pub fn build(self, reference: &str, sim: &mut Sim) -> Result<Part, PartError> {
        Ok(self.blueprint.build(reference, self.wiring, &self.firmware, sim)?)
    }
}

/// Why a part cannot be built by its name.
#[derive(Clone, Debug, PartialEq, Eq)]
#[non_exhaustive]
pub enum PartError {
    /// The registry has no part of the name.
    NoSuchPart(NoSuchPart),
    /// The part is in the registry, but cannot be built by name.
    NotBuildable { part: String, why: String },
    /// The part has no such pad on a pin of its package.
    NoSuchPad {
        part: String,
        pad: String,
        /// The pads its package has.
        pads: Vec<String>,
    },
    /// The part's package has no pin of the name.
    NoSuchPin { part: String, package: String, pin: String },
    /// The supply pin is on another net already.
    Supplied { part: String, pin: String },
    /// The pad is on another net already.
    Connected { part: String, pad: String },
    /// The fuse cannot be set.
    Fuse { part: String, error: SetupError },
    /// The part cannot be of the revision.
    Revision { part: String, error: SetupError },
    /// The parameter cannot be set.
    Param { part: String, error: SetupError },
    /// The memory cannot be programmed.
    Memory { part: String, error: SetupError },
    /// The firmware cannot be read.
    Firmware { part: String, error: LoadError },
    /// The part cannot be built as it was set up.
    Build(BuildError),
}

impl fmt::Display for PartError {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        match self {
            PartError::NoSuchPart(error) => error.fmt(f),
            PartError::NotBuildable { part, why } => write!(f, "cannot build the {part}: {why}"),
            PartError::NoSuchPad { part, pad, pads } => {
                write!(f, "the {part} has no pad {pad}. Its pads are {}", pads.join(", "))
            }
            PartError::NoSuchPin { part, package, pin } => {
                write!(f, "the {part}'s package, {package}, has no pin {pin}")
            }
            PartError::Supplied { part, pin } => {
                write!(f, "the {part}'s pin {pin} is on another net already")
            }
            PartError::Connected { part, pad } => {
                write!(f, "the {part}'s pad {pad} is on another net already")
            }
            PartError::Fuse { part, error } => {
                write!(f, "cannot set a fuse of the {part}: {error}")
            }
            PartError::Revision { part, error } => {
                write!(f, "cannot choose the revision of the {part}: {error}")
            }
            PartError::Param { part, error } => {
                write!(f, "cannot set a parameter of the {part}: {error}")
            }
            PartError::Memory { part, error } => write!(f, "cannot program the {part}: {error}"),
            PartError::Firmware { part, error } => {
                write!(f, "cannot read the firmware of the {part}: {error}")
            }
            PartError::Build(error) => error.fmt(f),
        }
    }
}

impl std::error::Error for PartError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            PartError::NoSuchPart(error) => Some(error),
            PartError::Fuse { error, .. }
            | PartError::Revision { error, .. }
            | PartError::Param { error, .. }
            | PartError::Memory { error, .. } => Some(error),
            PartError::Firmware { error, .. } => Some(error),
            PartError::Build(error) => Some(error),
            _ => None,
        }
    }
}

impl From<NoSuchPart> for PartError {
    fn from(error: NoSuchPart) -> Self {
        PartError::NoSuchPart(error)
    }
}

impl From<BuildError> for PartError {
    fn from(error: BuildError) -> Self {
        PartError::Build(error)
    }
}
