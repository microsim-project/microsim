//! The descriptions of the ATtiny2313A and the ATtiny4313 against Microchip's
//! ATDFs of them, the witnesses.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of doc8246B, the datasheet, that decides which.

use microsim_desc::{Chip, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn chips() -> [Chip; 2] {
    ["ATtiny2313A", "ATtiny4313"].map(description)
}

/// The ATDFs have no signals or pinouts, so that they are no witnesses of the
/// pads' functions and the packages' pins. The chips' own tests have those.
#[test]
fn the_chips_differ_from_their_atdfs_only_where_the_datasheet_says_so() {
    for chip in chips() {
        let atdf = atdf(&chip.name);
        assert!(atdf.peripherals.iter().flat_map(|p| &p.signals).all(|s| s.group == "P"));
        assert!(atdf.pinouts.is_empty());
        let name = &chip.name;
        let expected = [
            // Section 16.5.4.
            "USI.USIBR: not in the ATDF".to_owned(),
            // Section 8.5.2.
            "WDT.WDTCSR: the ATDF's WDTCR".to_owned(),
            // Table 9-1: RESET is vector 1, of no peripheral, and the names of
            // the others.
            "RESET: no peripheral's".to_owned(),
            "ANA_COMP: AC's ANALOG_COMP".to_owned(),
            "PCINT_B: EXINT's PCINT0".to_owned(),
            "USI_OVERFLOW: USI's USI_OVF".to_owned(),
            "EEPROM_Ready: EEPROM's EE_READY".to_owned(),
            "WDT_OVERFLOW: WDT's WDT".to_owned(),
            "PCINT_A: EXINT's PCINT1".to_owned(),
            "PCINT_D: EXINT's PCINT2".to_owned(),
            // Sections 26.1 and 26.2 name the packages 20P3 and 20S. The parts
            // with an R are the same on tape and reel.
            format!("part {name}-PU: 20P3, ATDF PDIP20"),
            format!("part {name}-SU: 20S, ATDF SOIC20"),
            format!("ATDF has part {name}-SUR"),
            format!("ATDF has part {name}-MUR"),
            format!("ATDF has part {name}-MMHR"),
            "package 20M1: not in the ATDF".to_owned(),
            "package 20M2: not in the ATDF".to_owned(),
            "package 20P3: not in the ATDF".to_owned(),
            "package 20S: not in the ATDF".to_owned(),
        ];
        let mut differences = differences(&chip, &atdf);
        let pads: Vec<_> = chip.pads.iter().map(|pad| format!("{}: ", pad.name)).collect();
        differences.retain(|line| !pads.iter().any(|pad| line.starts_with(pad)));
        assert_eq!(differences, expected, "{name}");
    }
}

/// Table 20-5 gives SUT1..0 and CKSEL3..0 as two fuses. The ATDF has one field
/// of six bits. Its CKSEL is shipped as 0010, 4 MHz, like table 20-5's, but
/// section 6.2.1 and table 6-3 have 0100, 8 MHz.
#[test]
fn the_fuses_and_lock_bits_differ_from_the_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        "fuse LOW: shipped 0x64, ATDF Some(98)",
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

/// Tables 20-3 to 20-5: the fuse bytes' default values, extended, high and low,
/// but CKSEL's, which is that of section 6.2.1. Table 20-1: the lock bits'.
#[test]
fn the_parts_are_shipped_as_tables_20_1_to_20_5_give() {
    let expected = [("LOW", 0x64), ("HIGH", 0xDF), ("EXTENDED", 0xFF), ("LOCKBIT", 0xFF)];
    for chip in chips() {
        let bytes = chip.fuses.iter().chain(&chip.locks);
        let shipped: Vec<_> = bytes.map(|byte| (&byte.name[..], byte.shipped)).collect();
        assert_eq!(shipped, expected, "{}", chip.name);
    }
}

#[test]
fn the_signatures_are_those_of_section_20_3_2() {
    let expected = [[0x1E, 0x91, 0x0A], [0x1E, 0x92, 0x0D]];
    for (chip, expected) in chips().iter().zip(expected) {
        assert_eq!(avr_core(chip).signature, expected, "{}", chip.name);
        assert_eq!(avr_core(chip).signature, atdf_signature(&atdf(&chip.name)));
    }
}

/// Table 9-1: the program addresses of the vectors are a word apart.
#[test]
fn a_vector_is_one_word() {
    assert!(chips().iter().all(|chip| avr_core(chip).vector_words == 1));
}

/// Table 9-1: the vectors and their numbers, from 1 for RESET. The family file
/// takes 1 away, so they are the vectors' indices.
#[test]
fn interrupts_are_the_vectors_of_table_9_1() {
    for chip in chips() {
        let mut vectors: Vec<_> = chip
            .peripherals
            .iter()
            .flat_map(|p| {
                p.interrupts.iter().map(move |i| (i.number + 1, &p.name[..], &i.name[..]))
            })
            .collect();
        vectors.sort_unstable();
        let expected = [
            (2, "EXINT", "INT0"),
            (3, "EXINT", "INT1"),
            (4, "TC1", "CAPT"),
            (5, "TC1", "COMPA"),
            (6, "TC1", "OVF"),
            (7, "TC0", "OVF"),
            (8, "USART", "RX"),
            (9, "USART", "UDRE"),
            (10, "USART", "TX"),
            (11, "AC", "ANALOG_COMP"),
            (12, "EXINT", "PCINT0"),
            (13, "TC1", "COMPB"),
            (14, "TC0", "COMPA"),
            (15, "TC0", "COMPB"),
            (16, "USI", "USI_START"),
            (17, "USI", "USI_OVF"),
            (18, "EEPROM", "EE_READY"),
            (19, "WDT", "WDT"),
            (20, "EXINT", "PCINT1"),
            (21, "EXINT", "PCINT2"),
        ];
        assert_eq!(vectors, expected);
    }
}

/// Table 7-1: what wakes the chip from power-down mode, and from standby mode,
/// which it has the same for.
#[test]
fn the_interrupts_wake_the_chip_as_in_table_7_1() {
    for chip in chips() {
        let interrupts = chip.peripherals.iter().flat_map(|p| &p.interrupts);
        let mut waking: Vec<_> =
            interrupts.filter(|i| i.wakeup.iter().any(|w| w == "down")).collect();
        waking.sort_by_key(|interrupt| interrupt.number);
        let waking: Vec<_> = waking.iter().map(|interrupt| &interrupt.name[..]).collect();
        assert_eq!(waking, ["INT0", "INT1", "PCINT0", "USI_START", "WDT", "PCINT1", "PCINT2"]);
    }
}

/// Section 7.5.2: each bit of PRR stops a peripheral's clock when set, and all
/// are 0 after reset. The ATDF has the timers' two as one field, PRTIM.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    for chip in chips() {
        let atdf = atdf(&chip.name);
        let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
        let prr = registers.iter().find(|r| r.name == "PRR").unwrap();
        let expected = [
            ("TC1", 3, "PRTIM"),
            ("TC0", 2, "PRTIM"),
            ("USI", 1, "PRUSI"),
            ("USART", 0, "PRUSART"),
        ];
        for (peripheral, bit, name) in expected {
            let gate = chip.peripheral(peripheral).unwrap().gate.clone().unwrap();
            assert_eq!((&gate.register[..], gate.bit), ("PRR", bit), "{peripheral}");
            assert!(!gate.on_when_set && gate.on_at_reset, "{peripheral}");
            let field = prr.bitfields.iter().find(|f| f.mask & 1 << bit != 0).unwrap();
            assert_eq!(field.name, name);
        }
        let gated = chip.peripherals.iter().filter(|p| p.gate.is_some()).count();
        assert_eq!(gated, expected.len());
    }
}

fn reset_of(chip: &Chip, peripheral: &str, name: &str) -> Reset {
    let peripheral = chip.peripheral(peripheral).unwrap();
    peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
}

/// Section 4.5: the stack pointer starts at RAMEND, which table 5-2 has at 0xDF
/// and 0x15F. Section 5.4.1: EEAR is undefined, but its bit 7 reads as zero on
/// the ATtiny2313A. Section 6.5.1: OSCCAL has seven bits. Section 10.3: port A
/// has three pins and port D seven.
#[test]
fn registers_reset_to_the_values_of_their_sections() {
    let [small, large] = chips();
    assert_eq!(reset_of(&small, "CPU", "SPL"), Reset { value: 0xDF, defined: 0xFF });
    assert_eq!(reset_of(&large, "CPU", "SP"), Reset { value: 0x015F, defined: 0xFFFF });
    assert_eq!(reset_of(&small, "EEPROM", "EEAR"), Reset { value: 0, defined: 0x80 });
    assert_eq!(reset_of(&large, "EEPROM", "EEAR"), Reset { value: 0, defined: 0 });
    for chip in [small, large] {
        assert_eq!(reset_of(&chip, "PORTA", "PINA"), Reset { value: 0, defined: 0xF8 });
        assert_eq!(reset_of(&chip, "PORTB", "PINB"), Reset { value: 0, defined: 0 });
        assert_eq!(reset_of(&chip, "PORTD", "PIND"), Reset { value: 0, defined: 0x80 });
        assert_eq!(reset_of(&chip, "CPU", "OSCCAL"), Reset { value: 0, defined: 0x80 });
    }
}

/// Table 21-1: pages of 16 and 32 words. The ATDF gives the page in bytes.
#[test]
fn the_flash_pages_are_those_of_table_21_1() {
    for (chip, words) in chips().iter().zip([16, 32]) {
        assert_eq!(avr_core(chip).page_words, Some(words), "{}", chip.name);
        let atdf = atdf(&chip.name);
        let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
        assert_eq!(flash.page_size, Some(2 * words), "{}", chip.name);
    }
}

/// Table 22-2: every part goes from 4 MHz at 1.8 V over 10 MHz at 2.7 V to 20
/// MHz at 4.5 V.
#[test]
fn the_speed_grade_is_that_of_table_22_2() {
    for chip in chips() {
        for part in &chip.parts {
            let expected = [(1800, 4), (2700, 10), (4500, 20)];
            assert_eq!(speed_grade(&chip, &part.name), expected, "{}", part.name);
        }
    }
}

/// The whole descriptions are checked against the datasheet.
#[test]
fn everything_is_checked() {
    for chip in chips() {
        assert_eq!(chip.unchecked(), [""; 0], "{}", chip.name);
    }
}
