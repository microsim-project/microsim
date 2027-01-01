//! The STM32U535's description against ST's SVD of it, the witness, and
//! against the description of the STM32U545. RM0456 rev 7 and DS14217 rev 5.

use std::collections::BTreeSet;

use microsim_desc::{Chip, Fuse, Peripheral};

use crate::u545_description::{DIFFERENCES, differences_of_first, svd, unchecked};

/// The peripherals of the U545 that DS14217 rev 5 table 2 does not have.
const MISSING: [&str; 4] = ["AES", "OTFDEC1", "PKA", "SAES"];

/// The U535's description, as the crate's files give it.
fn description() -> Chip {
    microsim_stm32::u5::stm32u535().unwrap_or_else(|error| panic!("{error}"))
}

fn u545() -> Chip {
    microsim_stm32::u5::stm32u545().unwrap_or_else(|error| panic!("{error}"))
}

fn is_missing(name: &str) -> bool {
    MISSING.contains(&name)
}

/// The two SVDs have the same mistakes in what both chips have.
#[test]
fn the_description_differs_from_the_svd_where_that_of_the_u545_does() {
    let of_both = |line: &&&str| !is_missing(line.split(['.', ':']).next().unwrap());
    let expected: Vec<_> = DIFFERENCES.iter().filter(of_both).copied().collect();
    assert_eq!(differences_of_first(&description(), &svd("STM32U535.svd")), expected);
}

#[test]
fn only_registers_of_other_kinds_are_unchecked() {
    assert_eq!(unchecked(&description()), [""; 0]);
}

/// DS14217 rev 5 gives its chip the peripherals, the pads and the electrical
/// characteristics that DS14216 rev 5 gives the U545, but for the crypto
/// peripherals and the oscillator of the SAES, the SHSI.
#[test]
fn the_chip_is_the_u545_without_its_crypto_peripherals() {
    let (ours, theirs) = (description(), u545());
    let both = theirs.peripherals.iter().filter(|peripheral| !is_missing(&peripheral.name));
    assert_eq!(ours.peripherals.iter().collect::<Vec<_>>(), both.collect::<Vec<&Peripheral>>());
    let parameters =
        theirs.parameters.iter().filter(|parameter| !parameter.symbol.contains("SHSI"));
    assert_eq!(ours.parameters.iter().collect::<Vec<_>>(), parameters.collect::<Vec<_>>());
    assert_eq!(ours.fuses.iter().collect::<Vec<_>>(), theirs.fuses.iter().collect::<Vec<&Fuse>>());
    let rest = |chip: Chip| Chip {
        name: String::new(),
        documents: Vec::new(),
        parts: Vec::new(),
        peripherals: Vec::new(),
        parameters: Vec::new(),
        ..chip
    };
    assert_eq!(rest(ours), rest(theirs));
}

/// RM0456 rev 7 table 186 without the vectors of the peripherals that the chip
/// lacks: 28, 93, 97 and 108. DS14217 rev 5 section 3.19.1 has "up to 114
/// maskable interrupt channels", as DS14216 has for the U545 with the four.
#[test]
fn the_interrupts_are_those_of_the_peripherals_it_has() {
    let vectors = |chip: Chip| -> BTreeSet<_> {
        chip.peripherals.iter().flat_map(|p| &p.interrupts).map(|i| i.number).collect()
    };
    let (ours, theirs) = (vectors(description()), vectors(u545()));
    assert_eq!(ours.len(), 110);
    assert_eq!(theirs.difference(&ours).copied().collect::<Vec<_>>(), [28, 93, 97, 108]);
}
