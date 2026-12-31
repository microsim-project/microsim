//! CH32V parts as blueprints: what a builder that knows a part only by its
//! name builds a CH32V through.

use microsim_core::part::{self, Blueprint};
use microsim_desc::Chip;
use microsim_loader::EM_RISCV;
use microsim_riscv::qingke::Cpu;
use microsim_stm32::blueprint::blueprint_with;

use crate::{Config, Error, v003};

/// The part `part` of `chip`, such as `"CH32V003F4P6"`, as it is shipped.
/// `chip` is one of [`CHIPS`](crate::CHIPS).
pub fn blueprint(chip: &Chip, part: &str) -> Result<Box<dyn Blueprint>, Error> {
    let family = match &chip.name[..] {
        "CH32V003" => v003::FAMILY,
        name => {
            return Err(Error { message: format!("the {name} is not a chip of this crate") });
        }
    };
    blueprint_with(family, chip, part, EM_RISCV, |config, reference, wiring, firmware, sim| {
        part::place::<Cpu>(Config(config), reference, wiring, firmware, sim)
    })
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

    #[test]
    fn a_part_takes_elf_files_for_risc_v() {
        let chip = v003::ch32v003().unwrap();
        assert_eq!(blueprint(&chip, "CH32V003F4P6").unwrap().elf_machine(), Some(EM_RISCV));
    }
}
