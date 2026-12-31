//! A part of this crate as a blueprint: what a builder that knows a part only
//! by its name builds a chip through.

use std::fmt;

use microsim_core::part::Blueprint;
use microsim_desc::Chip;

#[cfg(feature = "rp2040")]
mod rp2040;

/// The part `part` of `chip`, such as `"RP2040"`, as it is shipped. `chip` is
/// one of [`CHIPS`](crate::CHIPS).
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    if chip.part(part).is_none() {
        return Err(Error { message: format!("the {} has no part {part}", chip.name) });
    }
    match &chip.name[..] {
        #[cfg(feature = "rp2040")]
        "RP2040" => rp2040::blueprint(chip),
        name => Err(Error { message: format!("the {name} cannot be built by its name") }),
    }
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
