//! PY32 parts as blueprints: what a builder that knows a part only by its
//! name builds a PY32 through.

use microsim_core::part::Blueprint;
use microsim_desc::Chip;
use microsim_stm32::Error;
use microsim_stm32::blueprint::blueprint_in;

use crate::f0;

/// The part `part` of `chip`, such as `"PY32F030K28T6"`, as it is shipped.
/// `chip` is one of [`CHIPS`](crate::CHIPS).
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    match &chip.name[..] {
        "PY32F002A" => blueprint_in(f0::F002A_FAMILY, chip, part),
        "PY32F002B" => blueprint_in(f0::F002B_FAMILY, chip, part),
        "PY32F002B-C" => blueprint_in(f0::F002B_C_FAMILY, chip, part),
        "PY32F003" => blueprint_in(f0::F003_FAMILY, chip, part),
        "PY32F030" => blueprint_in(f0::FAMILY, chip, part),
        "PY32F040" => blueprint_in(f0::F040_FAMILY, chip, part),
        name => Err(Error { message: format!("the {name} is not a chip of this crate") }),
    }
}
