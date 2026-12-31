//! The description of the ATtiny1634 against Microchip's ATDF of it, the
//! witness.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of doc8303H, the datasheet, that decides which.

use microsim_desc::{Chip, Function, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn attiny1634() -> Chip {
    description("ATtiny1634")
}

#[test]
fn the_chip_differs_from_its_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        // Chapter 27: DWDR, at 0x4E.
        "CPU.DWDR: not in the ATDF",
        // Section 5.4.1 and chapter 27 have EEARL alone, and 0x3F reserved. The
        // ATDF has 16 bits.
        "EEPROM.EEARL: the ATDF's EEAR",
        "EEPROM.EEARL: 8 bits, ATDF 16",
        // Table 9-1: RESET is vector 1, of no peripheral, and QTRIP of the
        // touch hardware. The others have the names that our kinds give them.
        "RESET: no peripheral's",
        "ADC_READY: ADC's ADC",
        "USART0_RXS: USART0's START",
        "USART0_RXC: USART0's RX",
        "USART0_DRE: USART0's UDRE",
        "USART0_TXC: USART0's TX",
        "USART1_RXS: USART1's START",
        "USART1_RXC: USART1's RX",
        "USART1_DRE: USART1's UDRE",
        "USART1_TXC: USART1's TX",
        "USI_START: USI's USI_STR",
        "USI_OVERFLOW: USI's USI_OVF",
        "TWI: TWI's TWI_SLAVE",
        "QTRIP: no peripheral's",
        // Chapter 29: the ordering codes and the drawing codes of the packages.
        // The codes that end in R are parts on tape and reel.
        "ATDF has part ATtiny1634-MUR",
        "ATDF has part ATtiny1634R-MUR",
        "ATDF has part ATtiny1634-MNR",
        "part ATtiny1634-SU: 20S2, ATDF SOIC20",
        "ATDF has part ATtiny1634-SUR",
        "part ATtiny1634R-SU: 20S2, ATDF SOIC20",
        "ATDF has part ATtiny1634R-SUR",
        "package 20M1: not in the ATDF",
        "package 20S2: not in the ATDF",
    ];
    let chip = attiny1634();
    let is_of_a_pad = |line: &String| {
        let pad = line.split(':').next().unwrap();
        chip.pads.iter().any(|ours| ours.name == pad)
    };
    let (pads, differences): (Vec<_>, Vec<_>) =
        differences(&chip, &atdf(&chip.name)).into_iter().partition(is_of_a_pad);
    assert_eq!(differences, expected);
    // The ATDF has no pins and no signals. The next test is about those.
    assert!(pads.iter().all(|line| line.ends_with(", not in the ATDF")), "{pads:#?}");
}

/// Tables 10-3, 10-7 and 10-10, and figure 1-1 for the TWI's.
#[test]
fn the_pads_have_the_functions_of_tables_10_3_10_7_and_10_10() {
    let expected = [
        ("PA0", vec!["ADC.AREF"]),
        ("PA1", vec!["AC.AIN0"]),
        ("PA2", vec!["AC.AIN1"]),
        ("PA3", vec!["ADC.ADC0", "TC1.T"]),
        ("PA4", vec!["ADC.ADC1", "TC0.T"]),
        ("PA5", vec!["ADC.ADC2", "TC0.OCB"]),
        ("PA6", vec!["ADC.ADC3", "TC1.OCB"]),
        ("PA7", vec!["ADC.ADC4", "USART0.RXD"]),
        ("PB0", vec!["ADC.ADC5", "USART0.TXD"]),
        ("PB1", vec!["ADC.ADC6", "USART1.RXD", "USI.DI", "USI.SDA", "TWI.SDA"]),
        ("PB2", vec!["ADC.ADC7", "USART1.TXD", "USI.DO"]),
        ("PB3", vec!["ADC.ADC8", "TC1.OCA"]),
        ("PC0", vec!["ADC.ADC9", "USART0.XCK", "TC0.OCA"]),
        ("PC1", vec!["ADC.ADC10", "USART1.XCK", "USI.USCK", "USI.SCL", "TWI.SCL", "TC1.ICP"]),
        ("PC2", vec!["ADC.ADC11", "EXINT.INT0", "CPU.CLKO"]),
        ("PC3", vec!["RESET"]),
        ("PC4", vec!["CPU.XTAL2"]),
        ("PC5", vec!["CPU.XTAL1"]),
    ];
    let chip = attiny1634();
    assert_eq!(chip.pads.len(), 18);
    for (n, (name, others)) in expected.into_iter().enumerate() {
        let pad = chip.pads.iter().find(|pad| pad.name == name).unwrap();
        let function = |function: &Function| match &function.peripheral {
            Some(peripheral) => format!("{peripheral}.{}", function.signal),
            None => function.signal.clone(),
        };
        let mut functions: Vec<_> = pad.functions.iter().map(function).collect();
        functions.sort_unstable();
        let mut expected = vec![format!("EXINT.PCINT{n}")];
        expected.extend(others.into_iter().map(ToString::to_string));
        expected.sort_unstable();
        assert_eq!(functions, expected, "{name}");
    }
}

/// Table 22-5 gives SUT and CKSEL as two fuses, with bit 5 of the low byte
/// unused. The ATDF has one field.
#[test]
fn the_fuses_and_lock_bits_differ_from_the_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        "fuse LOW: CKSEL, not in the ATDF",
        "fuse LOW: SUT, not in the ATDF",
        "fuse LOW: the ATDF's SUT_CKSEL, not ours",
    ];
    let chip = attiny1634();
    let atdf = atdf(&chip.name);
    assert_eq!(fuse_differences(&chip, &atdf), expected);
    assert_eq!(lock_differences(&chip, &atdf), [""; 0]);
}

/// Tables 22-3 to 22-5: the fuse bytes' default values. Table 22-1: the lock
/// bits'.
#[test]
fn the_part_is_shipped_as_tables_22_1_and_22_3_to_22_5_give() {
    let expected = [("LOW", 0x62), ("HIGH", 0xDF), ("EXTENDED", 0xFF), ("LOCKBIT", 0xFF)];
    let chip = attiny1634();
    let bytes = chip.fuses.iter().chain(&chip.locks);
    let shipped: Vec<_> = bytes.map(|byte| (&byte.name[..], byte.shipped)).collect();
    assert_eq!(shipped, expected);
}

/// Table 22-7.
#[test]
fn the_signature_is_that_of_table_22_7() {
    let chip = attiny1634();
    assert_eq!(avr_core(&chip).signature, [0x1E, 0x94, 0x12]);
    assert_eq!(avr_core(&chip).signature, atdf_signature(&atdf(&chip.name)));
}

/// Table 9-1: the vectors and their numbers, from 1 for RESET, two words apart.
/// The family file takes 1 away, so they are the vectors' indices. Vector 28,
/// QTRIP, is of the touch hardware.
#[test]
fn interrupts_are_the_vectors_of_table_9_1() {
    let chip = attiny1634();
    assert_eq!(avr_core(&chip).vector_words, 2);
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
        (5, "EXINT", "PCINT2"),
        (6, "WDT", "WDT"),
        (7, "TC1", "CAPT"),
        (8, "TC1", "COMPA"),
        (9, "TC1", "COMPB"),
        (10, "TC1", "OVF"),
        (11, "TC0", "COMPA"),
        (12, "TC0", "COMPB"),
        (13, "TC0", "OVF"),
        (14, "AC", "ANA_COMP"),
        (15, "ADC", "ADC"),
        (16, "USART0", "START"),
        (17, "USART0", "RX"),
        (18, "USART0", "UDRE"),
        (19, "USART0", "TX"),
        (20, "USART1", "START"),
        (21, "USART1", "RX"),
        (22, "USART1", "UDRE"),
        (23, "USART1", "TX"),
        (24, "USI", "USI_STR"),
        (25, "USI", "USI_OVF"),
        (26, "TWI", "TWI_SLAVE"),
        (27, "EEPROM", "EE_RDY"),
    ];
    assert_eq!(vectors, expected);
}

/// Table 7-1: what wakes the chip from ADC noise reduction, standby and
/// power-down mode. RXCn does while the start frame detector is on (table
/// 16-15).
#[test]
fn the_interrupts_wake_the_chip_as_in_table_7_1() {
    let chip = attiny1634();
    let waking = |mode: &str| -> Vec<&str> {
        let interrupts = chip.peripherals.iter().flat_map(|p| &p.interrupts);
        let mut waking: Vec<_> =
            interrupts.filter(|i| i.wakeup.iter().any(|w| w == mode)).collect();
        waking.sort_by_key(|interrupt| interrupt.number);
        waking.iter().map(|interrupt| &interrupt.name[..]).collect()
    };
    let pins = ["INT0", "PCINT0", "PCINT1", "PCINT2", "WDT"];
    let with = |others: &[&'static str]| [&pins[..], others].concat();
    let deep = ["START", "RX", "START", "RX", "USI_STR", "TWI_SLAVE"];
    assert_eq!(waking("down"), with(&deep));
    assert_eq!(waking("standby"), with(&deep));
    let adc = ["ADC", "START", "RX", "START", "RX", "USI_STR", "TWI_SLAVE", "EE_RDY"];
    assert_eq!(waking("adc"), with(&adc));
}

/// Section 7.4.2: each bit of PRR stops a peripheral's clock when set, and all
/// are 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    let chip = attiny1634();
    let atdf = atdf(&chip.name);
    let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
    let prr = registers.iter().find(|r| r.name == "PRR").unwrap();
    let expected = [
        ("TWI", 6, "PRTWI"),
        ("TC1", 5, "PRTIM1"),
        ("TC0", 4, "PRTIM0"),
        ("USI", 3, "PRUSI"),
        ("USART1", 2, "PRUSART1"),
        ("USART0", 1, "PRUSART0"),
        ("ADC", 0, "PRADC"),
    ];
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

/// Section 4.8.2: the stack pointer starts at RAMEND, which table 5-2 has
/// at 0x04FF.
#[test]
fn sp_starts_at_the_end_of_sram() {
    let chip = attiny1634();
    let reset_of = |peripheral: &str, name: &str| {
        let peripheral = chip.peripheral(peripheral).unwrap();
        peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
    };
    assert_eq!(reset_of("CPU", "SP"), Reset { value: 0x04FF, defined: 0xFFFF });
    // Sections 10.4.9 and 10.4.13: port B has four pins, and port C six.
    assert_eq!(reset_of("PORTB", "PINB"), Reset { value: 0, defined: 0xF0 });
    assert_eq!(reset_of("PORTC", "PINC"), Reset { value: 0, defined: 0xC0 });
}

/// Table 23-1: pages of 16 words. The ATDF gives the page in bytes.
#[test]
fn a_flash_page_has_16_words() {
    let chip = attiny1634();
    assert_eq!(avr_core(&chip).page_words, Some(16));
    let atdf = atdf(&chip.name);
    let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
    assert_eq!(flash.page_size, Some(32));
}

/// The datasheet's front page and figure 24-1.
#[test]
fn the_speed_grades_are_those_of_the_front_page() {
    let grade = speed_grade(&attiny1634(), "ATtiny1634-SU");
    assert_eq!(grade, [(1800, 2), (2700, 8), (4500, 12)]);
}

/// The whole description is checked against the datasheet.
#[test]
fn everything_is_checked() {
    assert_eq!(attiny1634().unchecked(), [""; 0]);
}
