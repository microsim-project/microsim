//! The registry of parts, with every family enabled.

use microsim_registry::registry::{Family, find, parts};

/// A part of each family is found by its ordering code, in any case, with
/// its description and its package.
#[test]
fn a_part_of_each_family_is_found_by_name_with_its_description() {
    let expected = [
        ("atmega328p-pu", "ATmega328P-PU", Family::Avr, "ATmega328P", "28P3"),
        ("STM32C031F4P", "STM32C031F4P", Family::Stm32, "STM32C031", "TSSOP20"),
        ("py32f030f18p6", "PY32F030F18P6", Family::Py32, "PY32F030", "TSSOP20_F1"),
        ("py32f002aw15s6", "PY32F002AW15S6", Family::Py32, "PY32F002A", "SOP16_W1"),
        ("py32f002bf15p6", "PY32F002BF15P6", Family::Py32, "PY32F002B", "TSSOP20_F1"),
        ("py32f002bw15s7-c", "PY32F002BW15S7-C", Family::Py32, "PY32F002B-C", "SOP16_W1"),
        ("py32f003w16s6", "PY32F003W16S6", Family::Py32, "PY32F003", "SOP16_W1"),
        ("py32f021g18u6", "PY32F021G18U6", Family::Py32, "PY32F021", "QFN28_G1"),
        ("py32f031l18d6", "PY32F031L18D6", Family::Py32, "PY32F031", "DFN8_L1"),
        ("py32f032g18u7-b", "PY32F032G18U7-B", Family::Py32, "PY32F032", "QFN28_G1"),
        ("py32f040c1bt6", "PY32F040C1BT6", Family::Py32, "PY32F040", "LQFP48_C1"),
        ("py32f040c1bt7-e", "PY32F040C1BT7-E", Family::Py32, "PY32F040-E", "LQFP48_C1"),
        ("py32f071e18u7-e", "PY32F071E18U7-E", Family::Py32, "PY32F071-E", "QFN24_E1"),
        ("py32f072c1bt6", "PY32F072C1BT6", Family::Py32, "PY32F072", "LQFP48_C1"),
        ("py32f072c1bt7-e", "PY32F072C1BT7-E", Family::Py32, "PY32F072-E", "LQFP48_C1"),
        ("py32l020l15d6", "PY32L020L15D6", Family::Py32, "PY32L020", "DFN8_L1"),
        ("py32l090r2ct7", "PY32L090R2CT7", Family::Py32, "PY32L090", "LQFP64_R2"),
        ("ch32v003f4p6", "CH32V003F4P6", Family::Ch32, "CH32V003", "TSSOP20"),
        ("esp32-c3fh4", "ESP32-C3FH4", Family::Esp, "ESP32-C3", "QFN32"),
        ("stm8s103f3p", "STM8S103F3P", Family::Stm8, "STM8S103", "TSSOP20"),
        ("MSP430g2553in20", "MSP430G2553IN20", Family::Msp430, "MSP430G2553", "N20"),
        ("msp430fr2433irge", "MSP430FR2433IRGE", Family::Msp430, "MSP430FR2433", "RGE"),
        ("rp2040", "RP2040", Family::Rp, "RP2040", "QFN56"),
        ("rp2350a", "RP2350A", Family::Rp, "RP2350", "QFN60"),
        ("rp2350b", "RP2350B", Family::Rp, "RP2350", "QFN80"),
        ("nrf52840-qiaa-f", "nRF52840-QIAA-F", Family::Nrf, "nRF52840", "aQFN73"),
        ("lpc55s69jbd100", "LPC55S69JBD100", Family::Lpc, "LPC55S69", "HLQFP100"),
    ];
    for (asked, name, family, chip, package) in expected {
        let part = find(asked).unwrap_or_else(|error| panic!("{error}"));
        assert_eq!((part.name(), part.family, part.package()), (name, family, package));
        let described = part.chip().expect("the part is a chip");
        assert_eq!(described.name, chip);
        assert!(described.packages.contains(part.pinout));
    }
}

/// SCLS041 rev J section 5: the 16 pins of the N package, with VCC on 16 and
/// GND on 8.
#[test]
fn a_part_around_the_chips_is_found_by_name_with_its_pinout() {
    let part = find("sn74hc595n").unwrap_or_else(|error| panic!("{error}"));
    assert_eq!((part.name(), part.family, part.package()), ("SN74HC595N", Family::Parts, "N16"));
    assert!(part.chip().is_none());
    assert_eq!((part.pinout.count, part.pinout.pins.len()), (16, 14));
    assert_eq!(part.pinout.pin("14"), Some(&["SER".to_owned()][..]));
    let supplies = [("8", "GND"), ("16", "VCC")]
        .map(|(number, name)| (number.to_owned(), vec![name.to_owned()]));
    assert_eq!(part.pinout.supplies, supplies);
}

/// A 74HC595 has several makers and packages.
#[test]
fn a_part_number_without_its_maker_lists_the_parts_it_could_be() {
    let error = find("74HC595").expect_err("no part has that name");
    assert_eq!(
        error.to_string(),
        "no part is called 74HC595. Close to it: SN74HC595N (N16), SN74HC595D (D16), \
         SN74HC595DW (DW16), SN74HC595DB (DB16), SN74HC595PW (PW16)"
    );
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
