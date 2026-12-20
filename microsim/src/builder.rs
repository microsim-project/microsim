//! Building a part by its name, as a bill of materials has it.

use std::fmt;

use microsim_chipdesc::Package;
use microsim_core::chip::{BuildError, Wiring};
use microsim_core::part::{Blueprint, Part};
use microsim_core::sim::Sim;
use microsim_core::sim::net::{NetId, Rails};
use microsim_loader::{LoadError, Segment, parse_elf};

#[cfg(feature = "avr")]
use crate::avr;
use crate::registry::{self, Listing, NoSuchPart};
#[cfg(feature = "stm32")]
use crate::stm32;

/// Start building the part called `name`, in any case: its ordering code
/// as the [`registry`] has it, such as `"ATmega328P-PU"`, which fixes its
/// package.
///
/// The part is as it is shipped, with every pin on a net of its own, until
/// the builder says otherwise.
///
/// ```
/// # #[cfg(feature = "avr")]
/// # fn main() -> Result<(), microsim::PartError> {
/// use microsim::sim::Sim;
///
/// let mut sim = Sim::new();
/// let rails = sim.add_rails("VCC", "GND");
/// let led = sim.add_net("LED");
/// let u1 = microsim::part("ATmega328P-PU")?
///     .pad("PB5", led)?
///     .rails(rails)
///     .fuse("CKDIV8", 1)?
///     .build("U1", &mut sim)?;
/// assert_eq!(u1.pin("PB5"), Ok(led));
/// # Ok(())
/// # }
/// # #[cfg(not(feature = "avr"))]
/// # fn main() {}
/// ```
pub fn part(name: &str) -> Result<PartBuilder, PartError> {
    let listing = registry::find(name)?;
    let blueprint = blueprint(listing)?;
    let package = listing.chip.packages.iter().find(|package| package.name == listing.package());
    let package = package.expect("a description's parts come in packages it has");
    Ok(PartBuilder { listing, package, blueprint, wiring: Wiring::default(), firmware: Vec::new() })
}

/// The part as its family models it.
fn blueprint(listing: &Listing) -> Result<Box<dyn Blueprint>, PartError> {
    let not_buildable = |why: String| PartError::NotBuildable { part: listing.name().into(), why };
    match listing.family {
        #[cfg(feature = "avr")]
        registry::Family::Avr => avr::blueprint::blueprint(listing.chip, listing.name())
            .map_err(|error| not_buildable(error.to_string())),
        #[cfg(feature = "stm32")]
        registry::Family::Stm32 => stm32::blueprint::blueprint(listing.chip, listing.name())
            .map_err(|error| not_buildable(error.to_string())),
        family => Err(not_buildable(format!("{family:?} parts cannot be built by name yet"))),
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

    /// The package's pins that carry pads, by number, each with its pads.
    /// A pin with several pads has them bonded together.
    pub fn pins(&self) -> impl Iterator<Item = (u32, &'static [String])> {
        self.package.pins.iter().map(|(pin, pads)| (*pin, &pads[..]))
    }

    /// Put the pad called `pad`, such as `"PB5"`, on a net of the board.
    /// The part must have the pad on a pin of its package, and not on
    /// another net already.
    pub fn pad(mut self, pad: &str, net: NetId) -> Result<Self, PartError> {
        if !self.pins().any(|(_, pads)| pads.iter().any(|name| name == pad)) {
            let pads = self.pins().flat_map(|(_, pads)| pads.iter().cloned()).collect();
            return Err(PartError::NoSuchPad { part: self.name().into(), pad: pad.into(), pads });
        }
        self.connect(pad, net)?;
        Ok(self)
    }

    /// Put pin `pin` of the package on a net of the board, with every pad
    /// the pin carries. The pin must carry a pad: the supply pins are
    /// powered by [`PartBuilder::rails`].
    pub fn pin(mut self, pin: u32, net: NetId) -> Result<Self, PartError> {
        let Some((_, pads)) = self.pins().find(|&(number, _)| number == pin) else {
            let (part, package) = (self.name().into(), self.package().into());
            return Err(PartError::NoSuchPin { part, package, pin });
        };
        for pad in pads {
            self.connect(pad, net)?;
        }
        Ok(self)
    }

    fn connect(&mut self, pad: &str, net: NetId) -> Result<(), PartError> {
        match self.wiring.pins.insert(pad.to_owned(), net) {
            Some(other) if other != net => {
                Err(PartError::Connected { part: self.name().into(), pad: pad.into() })
            }
            _ => Ok(()),
        }
    }

    /// Power the part from `rails`. Building it fails without them, as
    /// nothing powers a part unless the board does.
    #[must_use]
    pub fn rails(mut self, rails: Rails) -> Self {
        self.wiring.rails = Some(rails);
        self
    }

    /// Set the fuse called `name`, such as `"CKSEL"`, to `value`, in the
    /// bits as the datasheet writes them, as a programmer does. An STM32's
    /// options are its fuses.
    pub fn fuse(mut self, name: &str, value: u32) -> Result<Self, PartError> {
        match self.blueprint.fuse(name, value) {
            Ok(()) => Ok(self),
            Err(why) => Err(PartError::Fuse { part: self.name().into(), why }),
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
        match parse_elf(elf, machine) {
            Ok(segments) => Ok(self.segments(&segments)),
            Err(error) => Err(PartError::Firmware { part: part(), error }),
        }
    }

    /// Put `segments` into the part's memory, each at its address: firmware
    /// that is not an ELF file, such as Intel HEX that
    /// [`parse_ihex`](crate::loader::parse_ihex) has read. Building the part
    /// fails if its memory does not take them.
    #[must_use]
    pub fn segments(mut self, segments: &[Segment]) -> Self {
        self.firmware.extend_from_slice(segments);
        self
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
    /// The part's package has no pin of the number that carries a pad.
    NoSuchPin { part: String, package: String, pin: u32 },
    /// The pad is on another net already.
    Connected { part: String, pad: String },
    /// The fuse cannot be set.
    Fuse { part: String, why: String },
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
                write!(f, "the {part}'s package, {package}, has no pin {pin} that carries a pad")
            }
            PartError::Connected { part, pad } => {
                write!(f, "the {part}'s pad {pad} is on another net already")
            }
            PartError::Fuse { part, why } => write!(f, "cannot set a fuse of the {part}: {why}"),
            PartError::Firmware { part, error } => {
                write!(f, "cannot read the firmware of the {part}: {error}")
            }
            PartError::Build(error) => error.fmt(f),
        }
    }
}

impl std::error::Error for PartError {}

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
