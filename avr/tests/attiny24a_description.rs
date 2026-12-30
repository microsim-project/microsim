//! The descriptions of the ATtiny24A, the ATtiny44A and the ATtiny84A against
//! Microchip's ATDFs of them, the witnesses.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of DS40002269A, the datasheet, that decides which.

use microsim_desc::{Chip, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn attiny24a() -> Chip {
    description("ATtiny24A")
}

fn attiny44a() -> Chip {
    description("ATtiny44A")
}

fn attiny84a() -> Chip {
    description("ATtiny84A")
}

fn chips() -> [Chip; 3] {
    [attiny24a(), attiny44a(), attiny84a()]
}

#[test]
fn the_chips_differ_from_their_atdfs_only_where_the_datasheet_says_so() {
    let common = [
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
    ];
    for chip in chips() {
        let mut expected = common.to_vec();
        if chip.name == "ATtiny84A" {
            // Section 24.3.
            expected.push("part ATtiny84A-MF: not in the ATDF");
        }
        assert_eq!(differences(&chip, &atdf(&chip.name)), expected, "{}", chip.name);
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
    for chip in chips() {
        let atdf = atdf(&chip.name);
        assert_eq!(fuse_differences(&chip, &atdf), expected, "{}", chip.name);
        assert_eq!(lock_differences(&chip, &atdf), [""; 0], "{}", chip.name);
    }
}

/// Tables 19-3 to 19-5: the fuse bytes' default values, low, high and extended.
/// Table 19-1: the lock bits'.
#[test]
fn the_parts_are_shipped_as_tables_19_1_to_19_5_give() {
    let expected = [("LOW", 0x62), ("HIGH", 0xDF), ("EXTENDED", 0xFF), ("LOCKBIT", 0xFF)];
    for chip in chips() {
        let bytes = chip.fuses.iter().chain(&chip.locks);
        let shipped: Vec<_> = bytes.map(|byte| (&byte.name[..], byte.shipped)).collect();
        assert_eq!(shipped, expected, "{}", chip.name);
    }
}

/// Table 19-7.
#[test]
fn the_signatures_are_those_of_table_19_7() {
    let expected = [[0x1E, 0x91, 0x0B], [0x1E, 0x92, 0x07], [0x1E, 0x93, 0x0C]];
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
}

/// Table 7-1: what wakes the chip from ADC noise reduction, power-down and
/// standby mode. Sections 14.3.5 and 14.5.2 add the USI's start condition.
#[test]
fn the_interrupts_wake_the_chip_as_in_table_7_1() {
    for chip in chips() {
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
}

/// Section 7.5.2: each bit of PRR stops a peripheral's clock when set, and all
/// are 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    for chip in chips() {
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
}

/// Section 4.8.1: the stack pointer starts at RAMEND, which figure 5-2 has at
/// 0x00DF, 0x015F and 0x025F. The first needs no SPH, section 4.5. Sections
/// 5.5.1 and 5.5.2: EEAR is undefined, and the bits read as zero that the
/// EEPROM's size leaves over.
#[test]
fn sp_starts_at_the_end_of_sram_and_eear_is_undefined() {
    let expected = [
        ("SPL", Reset { value: 0xDF, defined: 0xFF }, 0xFF80),
        ("SP", Reset { value: 0x015F, defined: 0xFFFF }, 0xFF00),
        ("SP", Reset { value: 0x025F, defined: 0xFFFF }, 0xFE00),
    ];
    for (chip, (sp, reset, eear)) in chips().iter().zip(expected) {
        assert_eq!(reset_of(chip, "CPU", sp), reset);
        assert_eq!(reset_of(chip, "EEPROM", "EEAR"), Reset { value: 0, defined: eear });
        // Section 10.3.7: port B has four pins.
        assert_eq!(reset_of(chip, "PORTB", "PINB"), Reset { value: 0, defined: 0xF0 });
    }
}

fn reset_of(chip: &Chip, peripheral: &str, name: &str) -> Reset {
    let peripheral = chip.peripheral(peripheral).unwrap();
    peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
}

/// Table 19-8: pages of 16, 32 and 32 words. The ATDF gives the page in bytes.
#[test]
fn a_flash_page_has_the_words_of_table_19_8() {
    for (chip, words) in chips().iter().zip([16, 32, 32]) {
        assert_eq!(avr_core(chip).page_words, Some(words));
        let atdf = atdf(&chip.name);
        let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
        assert_eq!(flash.page_size, Some(2 * words));
    }
}

/// Figure 1-1: the pins of the QFN packages marked "DNC", do not connect. The
/// others have none.
#[test]
fn six_pins_of_the_qfn_packages_are_not_connected() {
    for package in chips().iter().flat_map(|chip| &chip.packages) {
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
    for chip in chips() {
        assert_eq!(speed_grade(&chip, &format!("{}-PU", chip.name)), points);
    }
}

/// The packages and pads, which figure 1-1 and tables 1-1, 10-3 and 10-7 give
/// for the three chips at once.
#[test]
fn the_three_chips_have_the_same_pins() {
    let last = attiny84a();
    for chip in chips() {
        assert_eq!(chip.packages, last.packages, "{}", chip.name);
        assert_eq!(chip.pads, last.pads, "{}", chip.name);
    }
}

/// The whole description is checked against the datasheet.
#[test]
fn everything_is_checked() {
    for chip in chips() {
        assert_eq!(chip.unchecked(), [""; 0], "{}", chip.name);
    }
}
