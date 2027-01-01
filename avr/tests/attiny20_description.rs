//! The description of the ATtiny20 against Microchip's ATDF of it, the witness.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of doc8235F, the datasheet, that decides which.

use microsim_desc::{Chip, Function, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn attiny20() -> Chip {
    description("ATtiny20")
}

#[test]
fn the_chip_differs_from_its_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        // Section 4.8.2: "the SPH register has not been implemented".
        "CPU.SPL: the ATDF's SP",
        "CPU.SPL: 8 bits, ATDF 16",
        // Table 9-1: RESET is vector 1, of no peripheral, and QTRIP of the
        // touch hardware. The SPI's has the name that our kind gives it.
        "RESET: no peripheral's",
        "SPI: SPI's STC",
        "QTRIP: no peripheral's",
        // Table 10-7: CLKI, which we call XTAL1 as on the other chips, CKOUT
        // and RESET.
        "PB0: CPU.XTAL1, not in the ATDF",
        "PB2: CPU.CLKO, not in the ATDF",
        "PB3: RESET, not in the ATDF",
        // Section 24.1: the drawing codes of the packages.
        "part ATtiny20-UUR: 12U-1, ATDF WLCSP12",
        "part ATtiny20-XU: 14X, ATDF TSSOP14",
        "part ATtiny20-CCU: 15CC1, ATDF UFBGA15",
        "ATDF has package DIP",
        "ATDF has package UFBGA",
        "ATDF has package WLCSP",
        "package 12U-1: not in the ATDF",
        "package 14X: not in the ATDF",
        "package 15CC1: not in the ATDF",
    ];
    assert_eq!(differences(&attiny20(), &atdf("ATtiny20")), expected);
}

/// Tables 10-3 and 10-7.
#[test]
fn the_pads_have_the_functions_of_tables_10_3_and_10_7() {
    let expected = [
        ("PA0", vec!["ADC.ADC0"]),
        ("PA1", vec!["ADC.ADC1", "AC.AIN0"]),
        ("PA2", vec!["ADC.ADC2", "AC.AIN1"]),
        ("PA3", vec!["ADC.ADC3"]),
        ("PA4", vec!["ADC.ADC4"]),
        ("PA5", vec!["ADC.ADC5"]),
        ("PA6", vec!["ADC.ADC6", "SPI.SS"]),
        ("PA7", vec!["ADC.ADC7", "TC0.OCB", "TC1.ICP", "TC1.T", "TWI.SCL", "SPI.SCK"]),
        ("PB0", vec!["TC0.T", "CPU.XTAL1"]),
        ("PB1", vec!["TC1.OCA", "TWI.SDA", "SPI.MOSI"]),
        ("PB2", vec!["EXINT.INT0", "TC0.OCA", "TC1.OCB", "SPI.MISO", "CPU.CLKO"]),
        ("PB3", vec!["RESET"]),
    ];
    let chip = attiny20();
    assert_eq!(chip.pads.len(), 12);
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
    let chip = attiny20();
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
    let chip = attiny20();
    assert_eq!(avr_core(&chip).signature, [0x1E, 0x91, 0x0F]);
    assert_eq!(avr_core(&chip).signature, atdf_signature(&atdf(&chip.name)));
}

/// Table 9-1: the vectors and their numbers, from 1 for RESET, a word apart.
/// The family file takes 1 away, so they are the vectors' indices. Vector 17,
/// QTRIP, is of the touch hardware.
#[test]
fn interrupts_are_the_vectors_of_table_9_1() {
    let chip = attiny20();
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
        (15, "TWI", "TWI_SLAVE"),
        (16, "SPI", "STC"),
    ];
    assert_eq!(vectors, expected);
}

/// Table 7-1: what wakes the chip from the sleep modes other than idle.
#[test]
fn the_interrupts_wake_the_chip_as_in_table_7_1() {
    let chip = attiny20();
    let waking = |mode: &str| -> Vec<&str> {
        let interrupts = chip.peripherals.iter().flat_map(|p| &p.interrupts);
        let mut waking: Vec<_> =
            interrupts.filter(|i| i.wakeup.iter().any(|w| w == mode)).collect();
        waking.sort_by_key(|interrupt| interrupt.number);
        waking.iter().map(|interrupt| &interrupt.name[..]).collect()
    };
    let deep = ["INT0", "PCINT0", "PCINT1", "WDT", "TWI_SLAVE"];
    assert_eq!(waking("down"), deep);
    assert_eq!(waking("instant_standby"), deep);
    assert_eq!(waking("adc"), ["INT0", "PCINT0", "PCINT1", "WDT", "ADC", "TWI_SLAVE"]);
}

/// Section 7.5.2: each bit of PRR stops a peripheral's clock when set, and all
/// are 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    let chip = attiny20();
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

/// Section 4.8.2 and figure 5-1: SPL starts at RAMEND, 0xBF. Section 6.5.2:
/// CLKPS starts as 0011. Section 6.5.3: OSCCAL is the chip's calibration.
/// Section 10.4.9: port B has four pins.
#[test]
fn registers_reset_to_the_values_of_their_sections() {
    let chip = attiny20();
    let reset_of = |peripheral: &str, name: &str| {
        let peripheral = chip.peripheral(peripheral).unwrap();
        peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
    };
    assert_eq!(reset_of("CPU", "SPL"), Reset { value: 0xBF, defined: 0xFF });
    assert_eq!(reset_of("CPU", "CLKPSR"), Reset { value: 3, defined: 0xFF });
    assert_eq!(reset_of("CPU", "OSCCAL"), Reset { value: 0, defined: 0 });
    assert_eq!(reset_of("PORTB", "PINB"), Reset { value: 0, defined: 0xF0 });
}

/// Table 19-3: pages of 16 words. The ATDF has pages of 0x80 bytes.
#[test]
fn a_flash_page_has_16_words() {
    let chip = attiny20();
    assert_eq!(avr_core(&chip).page_words, Some(16));
    let atdf = atdf(&chip.name);
    let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
    assert_eq!(flash.page_size, Some(0x80));
}

/// Figure 20-1: 4 MHz at 1.8 V, 8 MHz at 2.7 V and 12 MHz at 4.5 V.
#[test]
fn the_speed_grades_are_those_of_figure_20_1() {
    let grade = speed_grade(&attiny20(), "ATtiny20-SSU");
    assert_eq!(grade, [(1800, 4), (2700, 8), (4500, 12)]);
}

/// The whole description is checked against the datasheet.
#[test]
fn everything_is_checked() {
    assert_eq!(attiny20().unchecked(), [""; 0]);
}
