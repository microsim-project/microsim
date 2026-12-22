//! The registry of parts, with every family enabled.

#![cfg(feature = "full")]

use microsim::registry::{Family, find, parts};

/// A part of each family is found by its ordering code, in any case, with
/// its description and its package.
#[test]
fn a_part_of_each_family_is_found_by_name_with_its_description() {
    let expected = [
        ("atmega328p-pu", "ATmega328P-PU", Family::Avr, "ATmega328P", "28P3"),
        ("STM32C031F4P", "STM32C031F4P", Family::Stm32, "STM32C031", "TSSOP20"),
        ("py32f030f18p6", "PY32F030F18P6", Family::Py32, "PY32F030", "TSSOP20_F1"),
        ("py32f002aw15s6", "PY32F002AW15S6", Family::Py32, "PY32F002A", "SOP16_W1"),
        ("py32f003w16s6", "PY32F003W16S6", Family::Py32, "PY32F003", "SOP16_W1"),
        ("stm8s103f3p", "STM8S103F3P", Family::Stm8, "STM8S103", "TSSOP20"),
        ("MSP430g2553in20", "MSP430G2553IN20", Family::Msp430, "MSP430G2553", "N20"),
        ("rp2040", "RP2040", Family::Rp, "RP2040", "QFN56"),
    ];
    for (asked, name, family, chip, package) in expected {
        let part = find(asked).unwrap_or_else(|error| panic!("{error}"));
        assert_eq!((part.name(), part.family, part.package()), (name, family, package));
        assert_eq!(part.chip.name, chip);
        assert!(part.chip.packages.iter().any(|package| package.name == part.package()));
    }
}

/// Names are matched without their case, so no two parts may differ only
/// in it, within a family or across families.
#[test]
fn no_two_parts_have_the_same_name_in_any_case() {
    let mut names: Vec<String> = parts().iter().map(|part| part.name().to_lowercase()).collect();
    let count = names.len();
    names.sort();
    names.dedup();
    assert_eq!(names.len(), count);
}

/// A chip's name alone does not say which package, so it is not a part:
/// the error lists the chip's parts.
#[test]
fn a_chips_name_is_refused_and_lists_its_parts() {
    let error = find("ATmega2560").expect_err("no part has that name");
    assert_eq!(
        error.to_string(),
        "no part is called ATmega2560. Close to it: ATmega2560-16AU (100A), ATmega2560V-8AU (100A)"
    );
}
