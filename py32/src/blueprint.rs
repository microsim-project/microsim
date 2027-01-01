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
        "PY32F021" => blueprint_in(f0::F021_FAMILY, chip, part),
        "PY32F030" => blueprint_in(f0::FAMILY, chip, part),
        "PY32F031" => blueprint_in(f0::F031_FAMILY, chip, part),
        "PY32F032" => blueprint_in(f0::F032_FAMILY, chip, part),
        "PY32F040-E" | "PY32F071-E" | "PY32F072-E" => blueprint_in(f0::F040_E_FAMILY, chip, part),
        "PY32F040" | "PY32F071" | "PY32F072" => blueprint_in(f0::F040_FAMILY, chip, part),
        "PY32L020" => blueprint_in(f0::L020_FAMILY, chip, part),
        "PY32L090" => blueprint_in(f0::L090_FAMILY, chip, part),
        name => Err(Error { message: format!("the {name} is not a chip of this crate") }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_part_of_every_chip_has_a_blueprint() {
        for chip in crate::CHIPS {
            let chip = chip().unwrap();
            for part in chip.parts.iter().map(|part| &part.name) {
                let built = blueprint(&chip, part);
                assert!(built.is_ok(), "{part}: {}", built.err().unwrap());
            }
        }
    }
}
