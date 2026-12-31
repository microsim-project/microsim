//! The description of the ATtiny43U against Microchip's ATDF of it, the
//! witness.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of doc8048C, the datasheet, that decides which.

use microsim_desc::{Chip, Function, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn attiny43u() -> Chip {
    description("ATtiny43U")
}

#[test]
fn the_chip_differs_from_its_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        // Section 17.6.1 and chapter 22: DWDR, at 0x47.
        "CPU.DWDR: not in the ATDF",
        // Table 10-1: RESET is vector 1, of no peripheral. The others have the
        // names that our kinds give them.
        "RESET: no peripheral's",
        "USI_START: USI's USI_STR",
        // Section 24.1: the ordering codes and the drawing codes of the
        // packages. The codes that end in R are parts on tape and reel.
        "ATDF has part ATtiny43U-MUR",
        "part ATtiny43U-SU: 20S2, ATDF SOIC20",
        "ATDF has part ATtiny43U-SUR",
        "package 20M1: not in the ATDF",
        "package 20S2: not in the ATDF",
    ];
    let chip = attiny43u();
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

/// Tables 11-3 and 11-8. Sections 1.1.6 and 1.1.7: VBAT and LSW are the boost
/// converter's, and no port's.
#[test]
fn the_pads_have_the_functions_of_tables_11_3_and_11_8() {
    let expected = [
        ("PA0", vec!["ADC.ADC0"]),
        ("PA1", vec!["ADC.ADC1"]),
        ("PA2", vec!["ADC.ADC2"]),
        ("PA3", vec!["ADC.ADC3"]),
        ("PA4", vec!["AC.AIN0"]),
        ("PA5", vec!["AC.AIN1"]),
        ("PA6", vec!["CPU.XTAL1"]),
        ("PA7", vec!["RESET"]),
        ("PB0", vec!["TC0.T"]),
        ("PB1", vec!["TC0.OCA"]),
        ("PB2", vec!["TC0.OCB"]),
        ("PB3", vec!["TC1.T", "CPU.CLKO"]),
        ("PB4", vec!["USI.DI", "USI.SDA", "TC1.OCA"]),
        ("PB5", vec!["USI.DO", "TC1.OCB"]),
        ("PB6", vec!["USI.USCK", "USI.SCL"]),
        ("PB7", vec!["EXINT.INT0"]),
        ("VBAT", vec!["ADC.VBAT"]),
        ("LSW", vec![]),
    ];
    let chip = attiny43u();
    assert_eq!(chip.pads.len(), expected.len());
    for (n, (name, others)) in expected.into_iter().enumerate() {
        let pad = chip.pads.iter().find(|pad| pad.name == name).unwrap();
        let function = |function: &Function| match &function.peripheral {
            Some(peripheral) => format!("{peripheral}.{}", function.signal),
            None => function.signal.clone(),
        };
        let mut functions: Vec<_> = pad.functions.iter().map(function).collect();
        functions.sort_unstable();
        let pin_change = (n < 16).then(|| format!("EXINT.PCINT{n}"));
        let mut expected = Vec::from_iter(pin_change);
        expected.extend(others.into_iter().map(ToString::to_string));
        expected.sort_unstable();
        assert_eq!(functions, expected, "{name}");
    }
}

/// Table 19-5 gives SUT1..0 and CKSEL3..0 as two fuses. The ATDF has one field
/// of six bits.
#[test]
fn the_fuses_and_lock_bits_differ_from_the_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        "fuse LOW: CKSEL, not in the ATDF",
        "fuse LOW: SUT, not in the ATDF",
        "fuse LOW: the ATDF's SUT_CKSEL, not ours",
    ];
    let chip = attiny43u();
    let atdf = atdf(&chip.name);
    assert_eq!(fuse_differences(&chip, &atdf), expected);
    assert_eq!(lock_differences(&chip, &atdf), [""; 0]);
}

/// Tables 19-3 to 19-5: the fuse bytes' default values. Table 19-1: the lock
/// bits'.
#[test]
fn the_part_is_shipped_as_tables_19_1_and_19_3_to_19_5_give() {
    let expected = [("LOW", 0x62), ("HIGH", 0xDF), ("EXTENDED", 0xFF), ("LOCKBIT", 0xFF)];
    let chip = attiny43u();
    let bytes = chip.fuses.iter().chain(&chip.locks);
    let shipped: Vec<_> = bytes.map(|byte| (&byte.name[..], byte.shipped)).collect();
    assert_eq!(shipped, expected);
}

/// Table 19-7.
#[test]
fn the_signature_is_that_of_table_19_7() {
    let chip = attiny43u();
    assert_eq!(avr_core(&chip).signature, [0x1E, 0x92, 0x0C]);
    assert_eq!(avr_core(&chip).signature, atdf_signature(&atdf(&chip.name)));
}

/// Table 10-1: the vectors and their numbers, from 1 for RESET, a word apart.
/// The family file takes 1 away, so they are the vectors' indices.
#[test]
fn interrupts_are_the_vectors_of_table_10_1() {
    let chip = attiny43u();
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
        (6, "TC1", "COMPA"),
        (7, "TC1", "COMPB"),
        (8, "TC1", "OVF"),
        (9, "TC0", "COMPA"),
        (10, "TC0", "COMPB"),
        (11, "TC0", "OVF"),
        (12, "AC", "ANA_COMP"),
        (13, "ADC", "ADC"),
        (14, "EEPROM", "EE_RDY"),
        (15, "USI", "USI_STR"),
        (16, "USI", "USI_OVF"),
    ];
    assert_eq!(vectors, expected);
}

/// Table 7-1: what wakes the chip from ADC noise reduction and power-down
/// mode. Sections 14.3.5 and 14.5.2 add the USI's start condition.
#[test]
fn the_interrupts_wake_the_chip_as_in_table_7_1() {
    let chip = attiny43u();
    let waking = |mode: &str| -> Vec<&str> {
        let interrupts = chip.peripherals.iter().flat_map(|p| &p.interrupts);
        let mut waking: Vec<_> =
            interrupts.filter(|i| i.wakeup.iter().any(|w| w == mode)).collect();
        waking.sort_by_key(|interrupt| interrupt.number);
        waking.iter().map(|interrupt| &interrupt.name[..]).collect()
    };
    assert_eq!(waking("down"), ["INT0", "PCINT0", "PCINT1", "WDT", "USI_STR"]);
    let adc = ["INT0", "PCINT0", "PCINT1", "WDT", "ADC", "EE_RDY", "USI_STR"];
    assert_eq!(waking("adc"), adc);
}

/// Section 7.5.2: each of the bits 3 to 0 of PRR stops a peripheral's clock
/// when set, and all are 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    let chip = attiny43u();
    let atdf = atdf(&chip.name);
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

/// Section 4.6: the stack pointer starts at RAMEND, which figure 5-2 has at
/// 0x015F. Section 5.5.1: EEAR is undefined, and its bits 7 and 6 read as zero.
#[test]
fn sp_starts_at_the_end_of_sram_and_eear_is_undefined() {
    let chip = attiny43u();
    let reset_of = |peripheral: &str, name: &str| {
        let peripheral = chip.peripheral(peripheral).unwrap();
        peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
    };
    assert_eq!(reset_of("CPU", "SP"), Reset { value: 0x015F, defined: 0xFFFF });
    assert_eq!(reset_of("EEPROM", "EEAR"), Reset { value: 0, defined: 0xC0 });
}

/// Table 19-8: pages of 32 words. The ATDF gives the page in bytes.
#[test]
fn a_flash_page_has_32_words() {
    let chip = attiny43u();
    assert_eq!(avr_core(&chip).page_words, Some(32));
    let atdf = atdf(&chip.name);
    let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
    assert_eq!(flash.page_size, Some(64));
}

/// Figure 1-1: pin 1 is PB0 of the SOIC and PB2 of the QFN.
#[test]
fn the_two_packages_have_the_pins_in_the_same_order() {
    let chip = attiny43u();
    let pins = |name: &str| -> Vec<String> {
        let package = chip.packages.iter().find(|package| package.name == name).unwrap();
        let mut pins: Vec<_> = package.pins.iter().chain(&package.supplies).collect();
        pins.sort_by_key(|pin| pin.0.parse::<usize>().unwrap());
        pins.into_iter().map(|pin| pin.1.join(" ")).collect()
    };
    let (mut soic, qfn) = (pins("20S2"), pins("20M1"));
    soic.rotate_left(2);
    assert_eq!(soic, qfn);
    assert_eq!(qfn[6..10], ["VCC", "GND", "LSW", "VBAT"]);
}

/// The datasheet's front page and figure 20-1.
#[test]
fn the_speed_grades_are_those_of_figure_20_1() {
    let grade = speed_grade(&attiny43u(), "ATtiny43U-SU");
    assert_eq!(grade, [(1800, 4), (2700, 8)]);
}

/// The whole description is checked against the datasheet.
#[test]
fn everything_is_checked() {
    assert_eq!(attiny43u().unchecked(), [""; 0]);
}
