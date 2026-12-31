//! The description of the ATtiny828 against Microchip's ATDF of it, the
//! witness.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of doc8371A, the datasheet, that decides which.

use microsim_desc::{Chip, Function, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn attiny828() -> Chip {
    description("ATtiny828")
}

#[test]
fn the_chip_differs_from_its_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        // Chapter 26: DWDR, at 0x51.
        "CPU.DWDR: not in the ATDF",
        // Section 5.4.1 and chapter 26 name EEARL alone. The ATDF has it and
        // EEAR at the same address.
        "EEPROM.EEARL: the ATDF's EEAR",
        // Table 16: RESET is vector 1, of no peripheral, and vector 26 is
        // reserved. It names the others ANA_COMP and SPM_RDY.
        "RESET: no peripheral's",
        "ANALOG_COMP: AC's ANA_COMP",
        "SPM_Ready: CPU's SPM_READY",
        "QTRIP: no peripheral's",
        // Section 28.1: the ordering codes and the drawing codes of the
        // packages. The codes that end in R are parts on tape and reel.
        "ATDF has part ATtiny828R-AUR",
        "ATDF has part ATtiny828-AUR",
        "part ATtiny828-MU: 32M1-A, ATDF VQFN32",
        "ATDF has part ATtiny828-MUR",
        "part ATtiny828R-MU: not in the ATDF",
        "package 32A: not in the ATDF",
        "package 32M1-A: not in the ATDF",
    ];
    let chip = attiny828();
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

/// Tables 21, 23, 25 and 27.
#[test]
fn the_pads_have_the_functions_of_tables_21_to_27() {
    let others = [
        ("PA1", vec!["AC.AIN0"]),
        ("PA2", vec!["AC.AIN1"]),
        ("PC0", vec!["TOCPM.TOCC0", "SPI.SS", "USART0.XCK"]),
        ("PC1", vec!["TOCPM.TOCC1", "EXINT.INT0", "CPU.CLKO"]),
        ("PC2", vec!["TOCPM.TOCC2", "USART0.RXD", "EXINT.INT1"]),
        ("PC3", vec!["TOCPM.TOCC3", "USART0.TXD"]),
        ("PC4", vec!["TOCPM.TOCC4"]),
        ("PC5", vec!["TOCPM.TOCC5", "TC1.ICP", "TC0.T"]),
        ("PC6", vec!["TOCPM.TOCC6", "CPU.XTAL1"]),
        ("PC7", vec!["TOCPM.TOCC7", "TC1.T"]),
        ("PD0", vec!["TWI.SDA", "SPI.MOSI"]),
        ("PD1", vec!["SPI.MISO"]),
        ("PD2", vec!["RESET"]),
        ("PD3", vec!["TWI.SCL", "SPI.SCK"]),
    ];
    let chip = attiny828();
    assert_eq!(chip.pads.len(), 28);
    for n in 0..28 {
        let name = format!("P{}{}", char::from(b"ABCD"[n / 8]), n % 8);
        let pad = chip.pads.iter().find(|pad| pad.name == name).unwrap();
        let function = |function: &Function| match &function.peripheral {
            Some(peripheral) => format!("{peripheral}.{}", function.signal),
            None => function.signal.clone(),
        };
        let mut functions: Vec<_> = pad.functions.iter().map(function).collect();
        functions.sort_unstable();
        let mut expected = vec![format!("ADC.ADC{n}"), format!("EXINT.PCINT{n}")];
        let others = others.iter().filter(|(pad, _)| *pad == name);
        expected.extend(others.flat_map(|(_, others)| others).map(ToString::to_string));
        expected.sort_unstable();
        assert_eq!(functions, expected, "{name}");
    }
}

/// Table 91 gives SUT and CKSEL as two fuses, with bits 3 and 2 of the low byte
/// unused. The ATDF has one field.
#[test]
fn the_fuses_and_lock_bits_differ_from_the_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        "fuse LOW: CKSEL, not in the ATDF",
        "fuse LOW: SUT, not in the ATDF",
        "fuse LOW: the ATDF's SUT_CKSEL, not ours",
    ];
    let chip = attiny828();
    let atdf = atdf(&chip.name);
    assert_eq!(fuse_differences(&chip, &atdf), expected);
    assert_eq!(lock_differences(&chip, &atdf), [""; 0]);
}

/// Tables 89 to 91: the fuse bytes' default values, low, high and extended.
/// Table 85: the lock bits'.
#[test]
fn the_part_is_shipped_as_tables_85_and_89_to_91_give() {
    let expected = [("LOW", 0x6E), ("HIGH", 0xDF), ("EXTENDED", 0xFF), ("LOCKBIT", 0xFF)];
    let chip = attiny828();
    let bytes = chip.fuses.iter().chain(&chip.locks);
    let shipped: Vec<_> = bytes.map(|byte| (&byte.name[..], byte.shipped)).collect();
    assert_eq!(shipped, expected);
}

/// Table 93.
#[test]
fn the_signature_is_that_of_table_93() {
    let chip = attiny828();
    assert_eq!(avr_core(&chip).signature, [0x1E, 0x93, 0x14]);
    assert_eq!(avr_core(&chip).signature, atdf_signature(&atdf(&chip.name)));
}

/// Table 16: the vectors and their numbers, from 1 for RESET, a word apart. The
/// family file takes 1 away, so they are the vectors' indices.
#[test]
fn interrupts_are_the_vectors_of_table_16() {
    let chip = attiny828();
    assert_eq!(avr_core(&chip).vector_words, 1);
    let mut vectors: Vec<_> = chip
        .peripherals
        .iter()
        .flat_map(|p| p.interrupts.iter().map(move |i| (i.number + 1, &p.name[..], &i.name[..])))
        .collect();
    vectors.sort_unstable();
    let expected = [
        (2, "EXINT", "INT0"),
        (3, "EXINT", "INT1"),
        (4, "EXINT", "PCINT0"),
        (5, "EXINT", "PCINT1"),
        (6, "EXINT", "PCINT2"),
        (7, "EXINT", "PCINT3"),
        (8, "WDT", "WDT"),
        (9, "TC1", "CAPT"),
        (10, "TC1", "COMPA"),
        (11, "TC1", "COMPB"),
        (12, "TC1", "OVF"),
        (13, "TC0", "COMPA"),
        (14, "TC0", "COMPB"),
        (15, "TC0", "OVF"),
        (16, "SPI", "STC"),
        (17, "USART0", "START"),
        (18, "USART0", "RX"),
        (19, "USART0", "UDRE"),
        (20, "USART0", "TX"),
        (21, "ADC", "ADC"),
        (22, "EEPROM", "EE_READY"),
        (23, "AC", "ANA_COMP"),
        (24, "TWI", "TWI_SLAVE"),
        (25, "CPU", "SPM_READY"),
    ];
    assert_eq!(vectors, expected);
}

/// Table 9: what wakes the chip from ADC noise reduction and power-down mode.
/// Of the external interrupts it names INT0 alone, where section 9.2.1 has INT1
/// wake the chip too. RXC does while the start frame detector is on (table 72).
#[test]
fn the_interrupts_wake_the_chip_as_in_table_9() {
    let chip = attiny828();
    let waking = |mode: &str| -> Vec<&str> {
        let interrupts = chip.peripherals.iter().flat_map(|p| &p.interrupts);
        let mut waking: Vec<_> =
            interrupts.filter(|i| i.wakeup.iter().any(|w| w == mode)).collect();
        waking.sort_by_key(|interrupt| interrupt.number);
        waking.iter().map(|interrupt| &interrupt.name[..]).collect()
    };
    let pins = ["INT0", "INT1", "PCINT0", "PCINT1", "PCINT2", "PCINT3"];
    let with = |others: &[&'static str]| [&pins[..], others].concat();
    assert_eq!(waking("down"), with(&["WDT", "START", "RX", "TWI_SLAVE"]));
    let adc = ["WDT", "START", "RX", "ADC", "EE_READY", "TWI_SLAVE", "SPM_READY"];
    assert_eq!(waking("adc"), with(&adc));
}

/// Section 7.4.2: each bit of PRR stops a peripheral's clock when set, and all
/// are 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    let chip = attiny828();
    let atdf = atdf(&chip.name);
    let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
    let prr = registers.iter().find(|r| r.name == "PRR").unwrap();
    let expected = [
        ("TWI", 7, "PRTWI"),
        ("TC0", 5, "PRTIM0"),
        ("TC1", 3, "PRTIM1"),
        ("SPI", 2, "PRSPI"),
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

/// Section 4.8.2: the stack pointer starts at RAMEND, which table 3 has at
/// 0x02FF.
#[test]
fn sp_starts_at_the_end_of_sram() {
    let chip = attiny828();
    let reset_of = |peripheral: &str, name: &str| {
        let peripheral = chip.peripheral(peripheral).unwrap();
        peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
    };
    assert_eq!(reset_of("CPU", "SP"), Reset { value: 0x02FF, defined: 0xFFFF });
    // Section 10.4.5: port D has four pins.
    assert_eq!(reset_of("PORTD", "PIND"), Reset { value: 0, defined: 0xF0 });
}

/// Table 94: pages of 32 words. The ATDF gives the page in bytes.
#[test]
fn a_flash_page_has_32_words() {
    let chip = attiny828();
    assert_eq!(avr_core(&chip).page_words, Some(32));
    let atdf = atdf(&chip.name);
    let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
    assert_eq!(flash.page_size, Some(64));
}

/// The datasheet's front page and figure 101.
#[test]
fn the_speed_grades_are_those_of_the_front_page() {
    let grade = speed_grade(&attiny828(), "ATtiny828-AU");
    assert_eq!(grade, [(1700, 2), (1800, 4), (2700, 10), (4500, 20)]);
}

/// The whole description is checked against the datasheet.
#[test]
fn everything_is_checked() {
    assert_eq!(attiny828().unchecked(), [""; 0]);
}
