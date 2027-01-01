//! The description of the ATtiny40 against Microchip's ATDF of it, the witness.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of doc8263B, the datasheet, that decides which.

use microsim_desc::{Chip, Function, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn attiny40() -> Chip {
    description("ATtiny40")
}

#[test]
fn the_chip_differs_from_its_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        // Table 9-1: RESET is vector 1, of no peripheral, and QTRIP of the
        // touch hardware. The SPI's has the name that our kind gives it.
        "RESET: no peripheral's",
        "SPI: SPI's STC",
        "QTRIP: no peripheral's",
        // Table 10-10: ICP1 and T1, whose timer the ATDF leaves out, CLKI,
        // which we call XTAL1 as on the other chips, CKOUT and RESET.
        "PC1: TC1.ICP, not in the ATDF",
        "PC1: TC1.T, not in the ATDF",
        "PC2: CPU.CLKO, not in the ATDF",
        "PC3: RESET, not in the ATDF",
        "PC5: CPU.XTAL1, not in the ATDF",
        // Chapter 24: the drawing codes of the packages.
        "part ATtiny40-SU: 20S2, ATDF SOIC20",
        "part ATtiny40-XU: 20X, ATDF TSSOP20",
        "ATDF has package DIP",
        "ATDF has package DIP",
        "package 20S2: not in the ATDF",
        "package 20X: not in the ATDF",
    ];
    assert_eq!(differences(&attiny40(), &atdf("ATtiny40")), expected);
}

/// Tables 10-3, 10-7 and 10-10.
#[test]
fn the_pads_have_the_functions_of_tables_10_3_10_7_and_10_10() {
    let expected = [
        ("PA0", vec!["ADC.ADC0"]),
        ("PA1", vec!["ADC.ADC1", "AC.AIN0"]),
        ("PA2", vec!["ADC.ADC2", "AC.AIN1"]),
        ("PA3", vec!["ADC.ADC3"]),
        ("PA4", vec!["ADC.ADC4", "TC0.T"]),
        ("PA5", vec!["ADC.ADC5", "TC0.OCB"]),
        ("PA6", vec!["ADC.ADC6"]),
        ("PA7", vec!["ADC.ADC7"]),
        ("PB0", vec!["ADC.ADC8"]),
        ("PB1", vec!["ADC.ADC9"]),
        ("PB2", vec!["ADC.ADC10"]),
        ("PB3", vec!["ADC.ADC11"]),
        ("PC0", vec!["TC0.OCA", "SPI.SS"]),
        ("PC1", vec!["TC1.ICP", "TC1.T", "TWI.SCL", "SPI.SCK"]),
        ("PC2", vec!["EXINT.INT0", "SPI.MISO", "CPU.CLKO"]),
        ("PC3", vec!["RESET"]),
        ("PC4", vec!["TWI.SDA", "SPI.MOSI"]),
        ("PC5", vec!["CPU.XTAL1"]),
    ];
    let chip = attiny40();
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

/// Table 19-5 has the configuration byte, and table 19-1 the lock bits.
#[test]
fn the_configuration_and_the_lock_bits_are_the_atdfs() {
    let chip = attiny40();
    let atdf = atdf(&chip.name);
    assert_eq!(fuse_differences(&chip, &atdf), [""; 0]);
    assert_eq!(lock_differences(&chip, &atdf), [""; 0]);
    let bytes = chip.fuses.iter().chain(&chip.locks);
    let shipped: Vec<_> = bytes.map(|byte| (&byte.name[..], byte.shipped)).collect();
    assert_eq!(shipped, [("BYTE0", 0xFF), ("LOCKBIT", 0xFF)]);
}

/// Table 19-7.
#[test]
fn the_signature_is_that_of_table_19_7() {
    let chip = attiny40();
    assert_eq!(avr_core(&chip).signature, [0x1E, 0x92, 0x0E]);
    assert_eq!(avr_core(&chip).signature, atdf_signature(&atdf(&chip.name)));
}

/// Table 9-1: the vectors and their numbers, from 1 for RESET, a word apart.
/// The family file takes 1 away, so they are the vectors' indices. Vector 18,
/// QTRIP, is of the touch hardware.
#[test]
fn interrupts_are_the_vectors_of_table_9_1() {
    let chip = attiny40();
    assert_eq!(avr_core(&chip).vector_words, 1);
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
        (16, "TWI", "TWI_SLAVE"),
        (17, "SPI", "STC"),
    ];
    assert_eq!(vectors, expected);
}

/// Table 7-1: what wakes the chip from the sleep modes other than idle.
#[test]
fn the_interrupts_wake_the_chip_as_in_table_7_1() {
    let chip = attiny40();
    let waking = |mode: &str| -> Vec<&str> {
        let interrupts = chip.peripherals.iter().flat_map(|p| &p.interrupts);
        let mut waking: Vec<_> =
            interrupts.filter(|i| i.wakeup.iter().any(|w| w == mode)).collect();
        waking.sort_by_key(|interrupt| interrupt.number);
        waking.iter().map(|interrupt| &interrupt.name[..]).collect()
    };
    let deep = ["INT0", "PCINT0", "PCINT1", "PCINT2", "WDT", "TWI_SLAVE"];
    assert_eq!(waking("down"), deep);
    assert_eq!(waking("instant_standby"), deep);
    assert_eq!(waking("adc"), ["INT0", "PCINT0", "PCINT1", "PCINT2", "WDT", "ADC", "TWI_SLAVE"]);
}

/// Section 7.5.2: each bit of PRR stops a peripheral's clock when set, and all
/// are 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    let chip = attiny40();
    let atdf = atdf(&chip.name);
    let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
    let prr = registers.iter().find(|r| r.name == "PRR").unwrap();
    let expected = [
        ("TWI", 4, "PRTWI"),
        ("SPI", 3, "PRSPI"),
        ("TC1", 2, "PRTIM1"),
        ("TC0", 1, "PRTIM0"),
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

/// Section 4.8.2 and figure 5-1: SP starts at RAMEND, 0x013F. Section 6.5.2:
/// CLKPS starts as 0011. Section 6.5.3: OSCCAL is the chip's calibration.
/// Sections 5.4.1 and 5.4.2: RAMAR and RAMDR are undefined. Sections 10.4.9 and
/// 10.4.13: port B has four pins, and port C six. Section 10.4.13 has PINC5 and
/// PINC4 start as 0, where PINC3 to PINC0 are N/A. They are pins too.
#[test]
fn registers_reset_to_the_values_of_their_sections() {
    let chip = attiny40();
    let reset_of = |peripheral: &str, name: &str| {
        let peripheral = chip.peripheral(peripheral).unwrap();
        peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
    };
    assert_eq!(reset_of("CPU", "SP"), Reset { value: 0x013F, defined: 0xFFFF });
    assert_eq!(reset_of("CPU", "CLKPSR"), Reset { value: 3, defined: 0xFF });
    assert_eq!(reset_of("CPU", "OSCCAL"), Reset { value: 0, defined: 0 });
    assert_eq!(reset_of("CPU", "RAMAR"), Reset { value: 0, defined: 0 });
    assert_eq!(reset_of("CPU", "RAMDR"), Reset { value: 0, defined: 0 });
    assert_eq!(reset_of("PORTB", "PINB"), Reset { value: 0, defined: 0xF0 });
    assert_eq!(reset_of("PORTC", "PINC"), Reset { value: 0, defined: 0xC0 });
}

/// Table 19-3: pages of 32 words. The ATDF has pages of 0x80 bytes.
#[test]
fn a_flash_page_has_32_words() {
    let chip = attiny40();
    assert_eq!(avr_core(&chip).page_words, Some(32));
    let atdf = atdf(&chip.name);
    let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
    assert_eq!(flash.page_size, Some(0x80));
}

/// Figure 20-1: 4 MHz at 1.8 V, 8 MHz at 2.7 V and 12 MHz at 4.5 V.
#[test]
fn the_speed_grades_are_those_of_figure_20_1() {
    let grade = speed_grade(&attiny40(), "ATtiny40-SU");
    assert_eq!(grade, [(1800, 4), (2700, 8), (4500, 12)]);
}

/// The whole description is checked against the datasheet.
#[test]
fn everything_is_checked() {
    assert_eq!(attiny40().unchecked(), [""; 0]);
}
