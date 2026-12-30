//! The ATtiny84A's description against Microchip's ATDF of it, the witness.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of DS40002269A, the datasheet, that decides which.

use microsim_desc::{Chip, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn attiny84a() -> Chip {
    description("ATtiny84A")
}

#[test]
fn the_84a_differs_from_its_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        // Section 17.6.1 and chapter 22: DWDR, at 0x47.
        "CPU.DWDR: not in the ATDF",
        // Table 9-1: RESET is vector 1, of no peripheral.
        "RESET: no peripheral's",
        // Tables 10-3 and 10-7 name the timers' signals as the ATDF does, with
        // the timer's number, which the description leaves out for every chip.
        // The ATDF's own names follow below.
        "PA3: TC0.T, not in the ATDF",
        "PA4: TC1.T, not in the ATDF",
        "PA5: TC1.OCB, not in the ATDF",
        "PA6: TC1.OCA, not in the ATDF",
        "PA7: TC0.OCB, not in the ATDF",
        "PA7: TC1.ICP, not in the ATDF",
        // Table 10-7: PB0 is XTAL1 and PB1 XTAL2, the oscillator's input and
        // output.
        "PB0: CPU.XTAL1, not in the ATDF",
        "PB1: CPU.XTAL2, not in the ATDF",
        "PB2: TC0.OCA, not in the ATDF",
        // Table 10-7: PB2 is CKOUT, the system clock output, and PB3 RESET,
        // which the description gives as the chip's signal.
        "PB2: CPU.CLKO, not in the ATDF",
        "PB3: RESET, not in the ATDF",
        "PA3: the ATDF's TC0.T0, not ours",
        "PA7: the ATDF's TC0.OC0B, not ours",
        "PB2: the ATDF's TC0.OC0A, not ours",
        "PA4: the ATDF's TC1.T1, not ours",
        "PA5: the ATDF's TC1.OC1B, not ours",
        "PA6: the ATDF's TC1.OC1A, not ours",
        "PA7: the ATDF's TC1.ICP1, not ours",
        // Section 24.3.
        "part ATtiny84A-MF: not in the ATDF",
    ];
    assert_eq!(differences(&attiny84a(), &atdf("ATtiny84A")), expected);
}

/// Table 19-5 gives SUT1..0 and CKSEL3..0 as two fuses. The ATDF has one field
/// of six bits.
#[test]
fn the_fuses_and_lock_bits_differ_from_the_atdf_only_where_the_datasheet_says_so() {
    let atdf = atdf("ATtiny84A");
    let expected = [
        "fuse LOW: CKSEL, not in the ATDF",
        "fuse LOW: SUT, not in the ATDF",
        "fuse LOW: the ATDF's SUT_CKSEL, not ours",
    ];
    assert_eq!(fuse_differences(&attiny84a(), &atdf), expected);
    assert_eq!(lock_differences(&attiny84a(), &atdf), [""; 0]);
}

/// Tables 19-3 to 19-5: the fuse bytes' default values, low, high and extended.
/// Table 19-1: the lock bits'.
#[test]
fn the_parts_are_shipped_as_tables_19_1_to_19_5_give() {
    let chip = attiny84a();
    let shipped: Vec<_> =
        chip.fuses.iter().chain(&chip.locks).map(|byte| (&byte.name[..], byte.shipped)).collect();
    let expected = [("LOW", 0x62), ("HIGH", 0xDF), ("EXTENDED", 0xFF), ("LOCKBIT", 0xFF)];
    assert_eq!(shipped, expected);
}

/// Table 19-7.
#[test]
fn the_signature_is_that_of_table_19_7() {
    let chip = attiny84a();
    assert_eq!(avr_core(&chip).signature, [0x1E, 0x93, 0x0C]);
    assert_eq!(avr_core(&chip).signature, atdf_signature(&atdf("ATtiny84A")));
}

/// Table 9-1: the program addresses of the vectors are a word apart.
#[test]
fn a_vector_is_one_word() {
    assert_eq!(avr_core(&attiny84a()).vector_words, 1);
}

/// Table 9-1: the vectors and their numbers, from 1 for RESET. The family file
/// takes 1 away, so they are the vectors' indices.
#[test]
fn interrupts_are_the_vectors_of_table_9_1() {
    let chip = attiny84a();
    let mut vectors: Vec<_> = chip
        .peripherals
        .iter()
        .flat_map(|p| p.interrupts.iter().map(move |i| (i.number + 1, &p.name[..], &i.name[..])))
        .collect();
    vectors.sort_unstable();
    let expected = [
        (2, "EXINT", "INT0"),
        (3, "EXINT", "PCINT0"),
        (4, "EXINT", "PCINT1"),
        (5, "WDT", "WDT"),
        (6, "TC1", "CAPT"),
        (7, "TC1", "COMPA"),
        (8, "TC1", "COMPB"),
        (9, "TC1", "OVF"),
        (10, "TC0", "COMPA"),
        (11, "TC0", "COMPB"),
        (12, "TC0", "OVF"),
        (13, "AC", "ANA_COMP"),
        (14, "ADC", "ADC"),
        (15, "EEPROM", "EE_RDY"),
        (16, "USI", "USI_STR"),
        (17, "USI", "USI_OVF"),
    ];
    assert_eq!(vectors, expected);
}

/// Table 7-1: what wakes the chip from ADC noise reduction, power-down and
/// standby mode. Sections 14.3.5 and 14.5.2 add the USI's start condition.
#[test]
fn the_interrupts_wake_the_chip_as_in_table_7_1() {
    let chip = attiny84a();
    let waking = |mode: &str| -> Vec<&str> {
        let interrupts = chip.peripherals.iter().flat_map(|p| &p.interrupts);
        let mut waking: Vec<_> =
            interrupts.filter(|i| i.wakeup.iter().any(|w| w == mode)).collect();
        waking.sort_by_key(|interrupt| interrupt.number);
        waking.iter().map(|interrupt| &interrupt.name[..]).collect()
    };
    let down = ["INT0", "PCINT0", "PCINT1", "WDT", "USI_STR"];
    assert_eq!(waking("down"), down);
    assert_eq!(waking("standby"), down);
    let adc = ["INT0", "PCINT0", "PCINT1", "WDT", "ADC", "EE_RDY", "USI_STR"];
    assert_eq!(waking("adc"), adc);
}

/// Section 7.5.2: each bit of PRR stops a peripheral's clock when set, and all
/// are 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    let chip = attiny84a();
    let atdf = atdf("ATtiny84A");
    let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
    let prr = registers.iter().find(|r| r.name == "PRR").unwrap();
    let expected =
        [("TC1", 3, "PRTIM1"), ("TC0", 2, "PRTIM0"), ("USI", 1, "PRUSI"), ("ADC", 0, "PRADC")];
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

/// Section 4.8.1: the stack pointer starts at RAMEND, 0x025F in figure 5-2.
/// Sections 5.5.1 and 5.5.2: EEAR is undefined, and bits 15 to 9 read as zero.
#[test]
fn sp_starts_at_the_end_of_sram_and_eear_is_undefined() {
    let chip = attiny84a();
    let reset = |peripheral: &str, name: &str| {
        let peripheral = chip.peripheral(peripheral).unwrap();
        peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
    };
    assert_eq!(reset("CPU", "SP"), Reset { value: 0x025F, defined: 0xFFFF });
    assert_eq!(reset("EEPROM", "EEAR"), Reset { value: 0, defined: 0xFE00 });
    // Section 10.3.7: port B has four pins.
    assert_eq!(reset("PORTB", "PINB"), Reset { value: 0, defined: 0xF0 });
}

/// Table 19-8: pages of 32 words. The ATDF gives the page in bytes.
#[test]
fn a_flash_page_has_32_words_as_in_table_19_8() {
    assert_eq!(avr_core(&attiny84a()).page_words, Some(32));
    let atdf = atdf("ATtiny84A");
    let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
    assert_eq!(flash.page_size, Some(64));
}

/// Figure 1-1: the pins of the QFN packages marked "DNC", do not connect. The
/// others have none.
#[test]
fn six_pins_of_the_qfn_packages_are_not_connected() {
    let chip = attiny84a();
    for package in &chip.packages {
        let expected = match &package.name[..] {
            "20M1" | "20M2" => ["6", "7", "10", "17", "18", "19"].as_slice(),
            _ => &[],
        };
        assert_eq!(package.unconnected, expected, "{}", package.name);
    }
}

/// The datasheet's front page and table 20-3.
#[test]
fn the_speed_grades_are_those_of_table_20_3() {
    let points = [(1800, 4), (2700, 10), (4500, 20)];
    assert_eq!(speed_grade(&attiny84a(), "ATtiny84A-PU"), points);
}

/// The whole description is checked against the datasheet.
#[test]
fn everything_is_checked() {
    assert_eq!(attiny84a().unchecked(), [""; 0]);
}
