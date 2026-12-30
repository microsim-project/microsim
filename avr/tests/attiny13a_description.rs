//! The description of the ATtiny13A against Microchip's ATDF of it, the
//! witness. Every difference is a mistake in one of the two, and is listed here
//! with the section of DS40002307A, the datasheet, that decides which.

use microsim_desc::{Chip, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn chip() -> Chip {
    description("ATtiny13A")
}

#[test]
fn the_chip_differs_from_its_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        // Section 5.5.1.
        "EEPROM.EEARL: the ATDF's EEAR",
        // Table 9-1: RESET is vector 1, of no peripheral.
        "RESET: no peripheral's",
        // Table 10-3: "INT0: External Interrupt 0 Input". The ATDF has INT.
        "PB1: EXINT.INT0, not in the ATDF",
        // Table 10-3: ADC1 is PB2, ADC3 PB3, ADC2 PB4 and ADC0 PB5. The ATDF
        // has them on a port A, which the chip does not have.
        "PB2: ADC.ADC1, not in the ATDF",
        // Table 10-3: PB3 is CLKI, the external clock input.
        "PB3: CPU.XTAL1, not in the ATDF",
        "PB3: ADC.ADC3, not in the ATDF",
        "PB4: ADC.ADC2, not in the ATDF",
        // Table 10-3: PB5 is RESET, which the description gives as the chip's
        // signal.
        "PB5: RESET, not in the ATDF",
        "PB5: ADC.ADC0, not in the ATDF",
        "PA0: the ATDF's ADC.ADC0, not ours",
        "PA1: the ATDF's ADC.ADC1, not ours",
        "PA2: the ATDF's ADC.ADC2, not ours",
        "PA3: the ATDF's ADC.ADC3, not ours",
        "PB1: the ATDF's EXINT.INT, not ours",
        // Chapter 22: the ATtiny13A comes in two SOIC packages, 8S2 and 8S1.
        // The ATDF has SOIC8 for both, which the witness takes for 8S2.
        "part ATtiny13A-SSH: 8S1, ATDF SOIC8",
        "part ATtiny13A-SSU: 8S1, ATDF SOIC8",
        "part ATtiny13A-SS7: 8S1, ATDF SOIC8",
        // Figure 1-1: GND is pin 8. The ATDF has it on the bottom pad, as pin
        // 21.
        "package 20M1: supply pins differ from the ATDF's",
        "package 8S1: not in the ATDF",
    ];
    assert_eq!(differences(&chip(), &atdf("ATtiny13A")), expected);
}

/// Table 17-4 gives SUT1..0 and CKSEL1..0 as two fuses. The ATDF has one field
/// of four bits.
#[test]
fn the_fuses_and_lock_bits_differ_from_the_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        "fuse LOW: CKSEL, not in the ATDF",
        "fuse LOW: SUT, not in the ATDF",
        "fuse LOW: the ATDF's SUT_CKSEL, not ours",
    ];
    let atdf = atdf("ATtiny13A");
    assert_eq!(fuse_differences(&chip(), &atdf), expected);
    assert_eq!(lock_differences(&chip(), &atdf), [""; 0]);
}

/// Tables 17-4 and 17-3: the fuse bytes' default values, low and high. Table
/// 17-1: the lock bits'.
#[test]
fn the_parts_are_shipped_as_tables_17_1_to_17_4_give() {
    let chip = chip();
    let bytes = chip.fuses.iter().chain(&chip.locks);
    let shipped: Vec<_> = bytes.map(|byte| (&byte.name[..], byte.shipped)).collect();
    assert_eq!(shipped, [("LOW", 0x6A), ("HIGH", 0xFF), ("LOCKBIT", 0xFF)]);
}

#[test]
fn the_signature_is_that_of_section_17_4() {
    assert_eq!(avr_core(&chip()).signature, [0x1E, 0x90, 0x07]);
    assert_eq!(avr_core(&chip()).signature, atdf_signature(&atdf("ATtiny13A")));
}

/// Table 9-1: the program addresses of the vectors are a word apart.
#[test]
fn a_vector_is_one_word() {
    assert_eq!(avr_core(&chip()).vector_words, 1);
}

/// Table 9-1: the vectors and their numbers, from 1 for RESET. The family file
/// takes 1 away, so they are the vectors' indices.
#[test]
fn interrupts_are_the_vectors_of_table_9_1() {
    let chip = chip();
    let mut vectors: Vec<_> = chip
        .peripherals
        .iter()
        .flat_map(|p| p.interrupts.iter().map(move |i| (i.number + 1, &p.name[..], &i.name[..])))
        .collect();
    vectors.sort_unstable();
    let expected = [
        (2, "EXINT", "INT0"),
        (3, "EXINT", "PCINT0"),
        (4, "TC0", "OVF"),
        (5, "EEPROM", "EE_RDY"),
        (6, "AC", "ANA_COMP"),
        (7, "TC0", "COMPA"),
        (8, "TC0", "COMPB"),
        (9, "WDT", "WDT"),
        (10, "ADC", "ADC"),
    ];
    assert_eq!(vectors, expected);
}

/// Table 7-1: what wakes the chip from ADC noise reduction and power-down mode.
#[test]
fn the_interrupts_wake_the_chip_as_in_table_7_1() {
    let chip = chip();
    let waking = |mode: &str| -> Vec<&str> {
        let interrupts = chip.peripherals.iter().flat_map(|p| &p.interrupts);
        let mut waking: Vec<_> =
            interrupts.filter(|i| i.wakeup.iter().any(|w| w == mode)).collect();
        waking.sort_by_key(|interrupt| interrupt.number);
        waking.iter().map(|interrupt| &interrupt.name[..]).collect()
    };
    assert_eq!(waking("down"), ["INT0", "PCINT0", "WDT"]);
    assert_eq!(waking("adc"), ["INT0", "PCINT0", "EE_RDY", "WDT", "ADC"]);
}

/// Section 7.5.3: each bit of PRR stops a peripheral's clock when set, and both
/// are 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    let (chip, atdf) = (chip(), atdf("ATtiny13A"));
    let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
    let prr = registers.iter().find(|r| r.name == "PRR").unwrap();
    let expected = [("TC0", 1, "PRTIM0"), ("ADC", 0, "PRADC")];
    for (peripheral, bit, name) in expected {
        let gate = chip.peripheral(peripheral).unwrap().gate.clone().unwrap();
        assert_eq!((&gate.register[..], gate.bit), ("PRR", bit), "{peripheral}");
        assert!(!gate.on_when_set && gate.on_at_reset, "{peripheral}");
        let field = prr.bitfields.iter().find(|f| f.mask == 1 << bit).unwrap();
        assert_eq!(field.name, name);
    }
    let gated = chip.peripherals.iter().filter(|p| p.gate.is_some()).count();
    assert_eq!(gated, expected.len());
}

fn reset_of(chip: &Chip, peripheral: &str, name: &str) -> Reset {
    let peripheral = chip.peripheral(peripheral).unwrap();
    peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
}

/// Section 4.6.1: SPL starts at RAMEND, which figure 5-2 has at 0x9F. Section
/// 5.5.1: EEARL is undefined, and its bits 7 and 6 read as zero. Section
/// 10.4.4: port B has six pins. Section 6.4.1: OSCCAL has seven bits.
#[test]
fn registers_reset_to_the_values_of_their_sections() {
    let chip = chip();
    assert_eq!(reset_of(&chip, "CPU", "SPL"), Reset { value: 0x9F, defined: 0xFF });
    assert_eq!(reset_of(&chip, "EEPROM", "EEARL"), Reset { value: 0, defined: 0xC0 });
    assert_eq!(reset_of(&chip, "PORTB", "PINB"), Reset { value: 0, defined: 0xC0 });
    assert_eq!(reset_of(&chip, "CPU", "OSCCAL"), Reset { value: 0, defined: 0x80 });
}

/// Table 17-5: pages of 16 words. The ATDF gives the page in bytes.
#[test]
fn a_flash_page_has_16_words() {
    assert_eq!(avr_core(&chip()).page_words, Some(16));
    let atdf = atdf("ATtiny13A");
    let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
    assert_eq!(flash.page_size, Some(32));
}

/// Figure 1-1: the pins of the QFN and DFN packages marked "DNC", do not
/// connect. The others have none.
#[test]
fn the_pins_marked_dnc_are_not_connected() {
    for package in &chip().packages {
        let expected = match &package.name[..] {
            "20M1" => 12,
            "10M1" => 2,
            _ => 0,
        };
        assert_eq!(package.unconnected.len(), expected, "{}", package.name);
        assert_eq!(package.pins.len() + package.supplies.len(), 8, "{}", package.name);
    }
}

/// Figure 18-1: every part goes from 4 MHz at 1.8 V to 20 MHz at 4.5 V.
#[test]
fn the_speed_grade_is_that_of_figure_18_1() {
    let chip = chip();
    for part in &chip.parts {
        assert_eq!(speed_grade(&chip, &part.name), [(1800, 4), (4500, 20)], "{}", part.name);
    }
}

/// The whole description is checked against the datasheet.
#[test]
fn everything_is_checked() {
    assert_eq!(chip().unchecked(), [""; 0]);
}
