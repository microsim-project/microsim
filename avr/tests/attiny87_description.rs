//! The descriptions of the ATtiny87 and the ATtiny167 against Microchip's ATDFs
//! of them, the witnesses.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of DS40002167A, the datasheet, that decides which.

use microsim_desc::{Chip, Function, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn chips() -> [Chip; 2] {
    ["ATtiny87", "ATtiny167"].map(description)
}

#[test]
fn the_chips_differ_from_their_atdfs_only_where_the_datasheet_says_so() {
    let expected = [
        // Section 15.6.6: LINBRR has two bytes, LINBRRL and LINBRRH.
        "LIN.LINBRR: the ATDF's LINBRRL",
        "LIN.LINBRR: 16 bits, ATDF 8",
        "ATDF has LINUART.LINBRRH at 0xCE",
        // Table 7-1: RESET is vector 1, of no peripheral.
        "RESET: no peripheral's",
        // Chapter 26: the drawing codes of the packages.
        "package 20S2: not in the ATDF",
        "package 20X: not in the ATDF",
        "package 32PN: not in the ATDF",
    ];
    for chip in chips() {
        let is_of_a_pad = |line: &String| {
            let pad = line.split(':').next().unwrap();
            chip.pads.iter().any(|ours| ours.name == pad)
        };
        let (pads, differences): (Vec<_>, Vec<_>) =
            differences(&chip, &atdf(&chip.name)).into_iter().partition(is_of_a_pad);
        // Chapter 26: the ordering codes and the packages' drawing codes. The
        // codes that end in R are parts on tape and reel, and those with A15
        // are not in the datasheet. The WQFN of the ATtiny167 is not in its
        // ATDF.
        let (mut parts, others): (Vec<_>, Vec<_>) =
            differences.into_iter().partition(|line| line.contains("part ATtiny"));
        parts.sort_unstable();
        let (more, tsb) = match &chip.name[..] {
            "ATtiny87" => (&["A15MD-VAO", "A15MZ", "A15SZ", "A15XD"][..], None),
            _ => (&[][..], Some("package TSB: not in the ATDF")),
        };
        let name = &chip.name;
        let mut expected_parts: Vec<_> =
            [("MU", "32PN", "VQFN32"), ("SU", "20S2", "SOIC20"), ("XU", "20X", "TSSOP20")]
                .map(|(code, ours, theirs)| format!("part {name}-{code}: {ours}, ATDF {theirs}"))
                .into();
        let reels = more.iter().chain(&["MUR", "SUR", "XUR"]);
        expected_parts.extend(reels.map(|code| format!("ATDF has part {name}-{code}")));
        expected_parts.extend(tsb.map(|_| format!("part {name}-MMU: not in the ATDF")));
        expected_parts.sort_unstable();
        assert_eq!(parts, expected_parts);
        let expected: Vec<_> = expected.into_iter().chain(tsb).collect();
        assert_eq!(others, expected, "{name}");
        // The ATDFs have no pins and no signals. The next test is about those.
        assert!(pads.iter().all(|line| line.ends_with(", not in the ATDF")), "{pads:#?}");
    }
}

/// Tables 9-3 and 9-6.
#[test]
fn the_pads_have_the_functions_of_tables_9_3_and_9_6() {
    let expected = [
        ("PA0", vec!["ADC.ADC0", "LIN.RXD"]),
        ("PA1", vec!["ADC.ADC1", "LIN.TXD"]),
        ("PA2", vec!["ADC.ADC2", "TC0.OCA", "USI.DO_ALT", "SPI.MISO"]),
        ("PA3", vec!["ADC.ADC3", "ADC.ISRC", "EXINT.INT1"]),
        ("PA4", vec!["ADC.ADC4", "TC1.ICP", "USI.DI_ALT", "USI.SDA_ALT", "SPI.MOSI"]),
        ("PA5", vec!["ADC.ADC5", "TC1.T", "USI.USCK_ALT", "USI.SCL_ALT", "SPI.SCK"]),
        ("PA6", vec!["ADC.ADC6", "AC.AIN0", "SPI.SS"]),
        ("PA7", vec!["ADC.ADC7", "AC.AIN1", "ADC.XREF", "ADC.AREF"]),
        ("PB0", vec!["TC1.OCAU", "USI.DI", "USI.SDA"]),
        ("PB1", vec!["TC1.OCBU", "USI.DO"]),
        ("PB2", vec!["TC1.OCAV", "USI.USCK", "USI.SCL"]),
        ("PB3", vec!["TC1.OCBV"]),
        ("PB4", vec!["TC1.OCAW", "CPU.XTAL1", "TC0.TOSC1"]),
        ("PB5", vec!["ADC.ADC8", "TC1.OCBW", "CPU.XTAL2", "CPU.CLKO", "TC0.TOSC2"]),
        ("PB6", vec!["ADC.ADC9", "TC1.OCAX", "EXINT.INT0"]),
        ("PB7", vec!["ADC.ADC10", "TC1.OCBX", "RESET"]),
    ];
    for chip in chips() {
        assert_eq!(chip.pads.len(), 16);
        for (n, (name, others)) in expected.iter().enumerate() {
            let pad = chip.pads.iter().find(|pad| pad.name == *name).unwrap();
            let function = |function: &Function| match &function.peripheral {
                Some(peripheral) => format!("{peripheral}.{}", function.signal),
                None => function.signal.clone(),
            };
            let mut functions: Vec<_> = pad.functions.iter().map(function).collect();
            functions.sort_unstable();
            let mut expected = vec![format!("EXINT.PCINT{n}")];
            expected.extend(others.iter().map(ToString::to_string));
            expected.sort_unstable();
            assert_eq!(functions, expected, "{name}");
        }
    }
}

/// Table 21-5 gives SUT1:0 and CKSEL3:0 as two fuses. The ATDFs have one field.
#[test]
fn the_fuses_and_lock_bits_differ_from_the_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        "fuse LOW: CKSEL, not in the ATDF",
        "fuse LOW: SUT, not in the ATDF",
        "fuse LOW: the ATDF's SUT_CKSEL, not ours",
    ];
    for chip in chips() {
        let atdf = atdf(&chip.name);
        assert_eq!(fuse_differences(&chip, &atdf), expected, "{}", chip.name);
        assert_eq!(lock_differences(&chip, &atdf), [""; 0], "{}", chip.name);
    }
}

/// Tables 21-3 to 21-5: the fuse bytes' default values. Table 21-1: the lock
/// bits'.
#[test]
fn the_parts_are_shipped_as_tables_21_1_and_21_3_to_21_5_give() {
    let expected = [("LOW", 0x62), ("HIGH", 0xDF), ("EXTENDED", 0xFF), ("LOCKBIT", 0xFF)];
    for chip in chips() {
        let bytes = chip.fuses.iter().chain(&chip.locks);
        let shipped: Vec<_> = bytes.map(|byte| (&byte.name[..], byte.shipped)).collect();
        assert_eq!(shipped, expected, "{}", chip.name);
    }
}

/// Table 21-6.
#[test]
fn the_signatures_are_those_of_table_21_6() {
    for (chip, second) in chips().iter().zip([0x93, 0x94]) {
        assert_eq!(avr_core(chip).signature, [0x1E, second, 0x87], "{}", chip.name);
        assert_eq!(avr_core(chip).signature, atdf_signature(&atdf(&chip.name)));
    }
}

/// Table 7-1: the program addresses of the ATtiny87's vectors are a word apart,
/// and those of the ATtiny167's two.
#[test]
fn a_vector_is_one_word_or_two() {
    assert_eq!(chips().map(|chip| avr_core(&chip).vector_words), [1, 2]);
}

/// Table 7-1: the vectors and their numbers, from 1 for RESET. The family file
/// takes 1 away, so they are the vectors' indices.
#[test]
fn interrupts_are_the_vectors_of_table_7_1() {
    let expected = [
        (2, "EXINT", "INT0"),
        (3, "EXINT", "INT1"),
        (4, "EXINT", "PCINT0"),
        (5, "EXINT", "PCINT1"),
        (6, "WDT", "WDT"),
        (7, "TC1", "CAPT"),
        (8, "TC1", "COMPA"),
        (9, "TC1", "COMPB"),
        (10, "TC1", "OVF"),
        (11, "TC0", "COMPA"),
        (12, "TC0", "OVF"),
        (13, "LIN", "LIN_TC"),
        (14, "LIN", "LIN_ERR"),
        (15, "SPI", "STC"),
        (16, "ADC", "ADC"),
        (17, "EEPROM", "EE_RDY"),
        (18, "AC", "ANA_COMP"),
        (19, "USI", "USI_START"),
        (20, "USI", "USI_OVF"),
    ];
    for chip in chips() {
        let interrupts = chip.peripherals.iter().flat_map(|p| {
            p.interrupts.iter().map(move |i| (i.number + 1, &p.name[..], &i.name[..]))
        });
        let mut vectors: Vec<_> = interrupts.collect();
        vectors.sort_unstable();
        assert_eq!(vectors, expected, "{}", chip.name);
    }
}

/// Table 5-1: what wakes the chip from ADC noise reduction, power-down and
/// power-save mode. TIMER0_COMPA and TIMER0_OVF only do while the timer runs
/// asynchronously, which the model knows.
#[test]
fn the_interrupts_wake_the_chip_as_in_table_5_1() {
    for chip in chips() {
        let waking = |mode: &str| -> Vec<u32> {
            let interrupts = chip.peripherals.iter().flat_map(|p| &p.interrupts);
            let waking = interrupts.filter(|i| i.wakeup.iter().any(|w| w == mode));
            let mut numbers: Vec<_> = waking.map(|interrupt| interrupt.number + 1).collect();
            numbers.sort_unstable();
            numbers
        };
        // INT0, INT1, PCINT0, PCINT1, WDT and USI_START.
        assert_eq!(waking("down"), [2, 3, 4, 5, 6, 19]);
        assert_eq!(waking("save"), [2, 3, 4, 5, 6, 11, 12, 19]);
        // And ADC and EE_RDY.
        assert_eq!(waking("adc"), [2, 3, 4, 5, 6, 11, 12, 16, 17, 19]);
    }
}

/// Section 5.9.3: each bit of PRR stops a peripheral's clock when set, and all
/// are 0 after reset. The ATDFs name the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    let expected = [
        ("LIN", 5, "PRLIN"),
        ("SPI", 4, "PRSPI"),
        ("TC1", 3, "PRTIM1"),
        ("TC0", 2, "PRTIM0"),
        ("USI", 1, "PRUSI"),
        ("ADC", 0, "PRADC"),
    ];
    for chip in chips() {
        let atdf = atdf(&chip.name);
        let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
        let prr = registers.iter().find(|r| r.name == "PRR").unwrap();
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
}

/// Section 2.5.1: the stack pointer starts at RAMEND, which table 3-1 has at
/// 0x02FF.
#[test]
fn sp_starts_at_the_end_of_sram() {
    for chip in chips() {
        let cpu = chip.peripheral("CPU").unwrap();
        let sp = cpu.registers.iter().find(|r| r.name == "SP").unwrap();
        assert_eq!(sp.reset, Reset { value: 0x02FF, defined: 0xFFFF }, "{}", chip.name);
    }
}

/// Table 21-7: pages of 64 words. The ATDFs give the page in bytes.
#[test]
fn a_flash_page_has_64_words() {
    for chip in chips() {
        assert_eq!(avr_core(&chip).page_words, Some(64));
        let atdf = atdf(&chip.name);
        let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
        assert_eq!(flash.page_size, Some(128), "{}", chip.name);
    }
}

/// Figure 22-1.
#[test]
fn the_speed_grades_are_those_of_figure_22_1() {
    for chip in chips() {
        let grade = speed_grade(&chip, &format!("{}-SU", chip.name));
        assert_eq!(grade, [(1800, 4), (2700, 8), (4500, 16)], "{}", chip.name);
    }
}

/// The whole descriptions are checked against the datasheet.
#[test]
fn everything_is_checked() {
    for chip in chips() {
        assert_eq!(chip.unchecked(), [""; 0], "{}", chip.name);
    }
}
