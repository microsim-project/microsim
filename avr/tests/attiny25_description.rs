//! The descriptions of the ATtiny25, the ATtiny45 and the ATtiny85 against
//! Microchip's ATDFs of them, the witnesses.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of doc2586Q, the datasheet, that decides which.

use microsim_desc::{Chip, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn attiny25() -> Chip {
    description("ATtiny25")
}

fn attiny45() -> Chip {
    description("ATtiny45")
}

fn attiny85() -> Chip {
    description("ATtiny85")
}

fn chips() -> [Chip; 3] {
    [attiny25(), attiny45(), attiny85()]
}

#[test]
fn the_chips_differ_from_their_atdfs_only_where_the_datasheet_says_so() {
    let common = [
        // Section 14.1.1.
        "TC1.DTPS1: the ATDF's DTPS",
        // Table 9-1: RESET is vector 1, of no peripheral.
        "RESET: no peripheral's",
        // Table 10-3 names the timers' signals as the ATDF does, with the
        // timer's number, which the description leaves out for every chip. A
        // leading underscore is the overline of an inverted output. The ATDF's
        // own names follow below.
        "PB0: TC0.OCA, not in the ATDF",
        "PB0: TC1._OCA, not in the ATDF",
        "PB1: TC0.OCB, not in the ATDF",
        "PB1: TC1.OCA, not in the ATDF",
        "PB2: TC0.T, not in the ATDF",
        // Table 10-3: PB3 is XTAL1 and PB4 XTAL2, the oscillator's input and
        // output.
        "PB3: CPU.XTAL1, not in the ATDF",
        // Table 10-3: "ADC3: ADC Input Channel 3".
        "PB3: ADC.ADC3, not in the ATDF",
        "PB3: TC1._OCB, not in the ATDF",
        "PB4: CPU.XTAL2, not in the ATDF",
        // Table 10-3: PB4 is CLKO, the system clock output, and PB5 RESET,
        // which the description gives as the chip's signal.
        "PB4: CPU.CLKO, not in the ATDF",
        "PB4: TC1.OCB, not in the ATDF",
        "PB5: RESET, not in the ATDF",
        "PB2: the ATDF's TC0.T0, not ours",
        "PB1: the ATDF's TC0.OC0B, not ours",
        "PB0: the ATDF's TC0.OC0A, not ours",
        "PB4: the ATDF's TC1.OC1B, not ours",
        "PB3: the ATDF's TC1.OC1BINV, not ours",
        "PB1: the ATDF's TC1.OC1A, not ours",
        "PB0: the ATDF's TC1.OC1AINV, not ours",
    ];
    // Section 25.1: the ATtiny25 comes in two SOIC packages, 8S2 and S8S1. The
    // ATDF has SOIC8 for both, which the witness takes for 8S2.
    let narrow = [
        "part ATtiny25V-10SSU: S8S1, ATDF SOIC8",
        "part ATtiny25V-10SSH: S8S1, ATDF SOIC8",
        "part ATtiny25V-10SSN: S8S1, ATDF SOIC8",
        "part ATtiny25-20SSU: S8S1, ATDF SOIC8",
        "part ATtiny25-20SSH: S8S1, ATDF SOIC8",
        "part ATtiny25-20SSN: S8S1, ATDF SOIC8",
        "package S8S1: not in the ATDF",
    ];
    // Sections 25.2 and 25.3: the parts of 20 MHz have no V.
    let of_20_mhz = |chip: &str, theirs: &[&str], ours: &[&str]| -> Vec<String> {
        let theirs = theirs.iter().map(|code| format!("ATDF has part {chip}V-20{code}"));
        let ours = ours.iter().map(|code| format!("part {chip}-20{code}: not in the ATDF"));
        theirs.chain(ours).collect()
    };
    let own = [
        narrow.map(String::from).to_vec(),
        of_20_mhz("ATtiny45", &["PU", "SU", "SH", "XU", "MU"], &["MU", "PU", "SH", "SU", "XU"]),
        of_20_mhz("ATtiny85", &["PU", "SU", "SH", "MU"], &["MU", "PU", "SH", "SU"]),
    ];
    for (chip, own) in chips().iter().zip(own) {
        let expected: Vec<_> = common.into_iter().map(String::from).chain(own).collect();
        assert_eq!(differences(chip, &atdf(&chip.name)), expected, "{}", chip.name);
    }
}

/// Table 20-5 gives SUT1..0 and CKSEL3..0 as two fuses. The ATDF has one field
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

/// Tables 20-3 to 20-5: the fuse bytes' default values, extended, high and low.
/// Table 20-1: the lock bits'.
#[test]
fn the_parts_are_shipped_as_tables_20_1_to_20_5_give() {
    let expected = [("LOW", 0x62), ("HIGH", 0xDF), ("EXTENDED", 0xFF), ("LOCKBIT", 0xFF)];
    for chip in chips() {
        let bytes = chip.fuses.iter().chain(&chip.locks);
        let shipped: Vec<_> = bytes.map(|byte| (&byte.name[..], byte.shipped)).collect();
        assert_eq!(shipped, expected, "{}", chip.name);
    }
}

/// Table 20-7.
#[test]
fn the_signatures_are_those_of_table_20_7() {
    let expected = [[0x1E, 0x91, 0x08], [0x1E, 0x92, 0x06], [0x1E, 0x93, 0x0B]];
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
            (4, "TC1", "COMPA"),
            (5, "TC1", "OVF"),
            (6, "TC0", "OVF"),
            (7, "EEPROM", "EE_RDY"),
            (8, "AC", "ANA_COMP"),
            (9, "ADC", "ADC"),
            (10, "TC1", "COMPB"),
            (11, "TC0", "COMPA"),
            (12, "TC0", "COMPB"),
            (13, "WDT", "WDT"),
            (14, "USI", "USI_START"),
            (15, "USI", "USI_OVF"),
        ];
        assert_eq!(vectors, expected);
    }
}

/// Table 7-1: what wakes the chip from ADC noise reduction and power-down mode.
/// Section 15.5.3 adds that the USI's start condition does from all.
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
        assert_eq!(waking("down"), ["INT0", "PCINT0", "WDT", "USI_START"]);
        let adc = ["INT0", "PCINT0", "EE_RDY", "ADC", "WDT", "USI_START"];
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

/// Section 4.6.1: the stack pointer starts at RAMEND, which figure 5-2 has at
/// 0x00DF, 0x015F and 0x025F. The first needs no SPH, section 4.6. Sections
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
        // Section 10.4.4: port B has six pins.
        assert_eq!(reset_of(chip, "PORTB", "PINB"), Reset { value: 0, defined: 0xC0 });
    }
}

fn reset_of(chip: &Chip, peripheral: &str, name: &str) -> Reset {
    let peripheral = chip.peripheral(peripheral).unwrap();
    peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
}

/// Table 20-8: pages of 16, 32 and 32 words. The ATDF gives the page in bytes.
#[test]
fn a_flash_page_has_the_words_of_table_20_8() {
    for (chip, words) in chips().iter().zip([16, 32, 32]) {
        assert_eq!(avr_core(chip).page_words, Some(words));
        let atdf = atdf(&chip.name);
        let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
        assert_eq!(flash.page_size, Some(2 * words));
    }
}

/// Figure 1-1: the pins of the QFN package marked "DNC", do not connect. The
/// others have none.
#[test]
fn twelve_pins_of_the_qfn_package_are_not_connected() {
    for package in chips().iter().flat_map(|chip| &chip.packages) {
        let expected = if package.name == "20M1" { 12 } else { 0 };
        assert_eq!(package.unconnected.len(), expected, "{}", package.name);
        assert_eq!(package.pins.len() + package.supplies.len(), 8, "{}", package.name);
    }
}

/// Figures 21-1 and 21-2: the parts with a V run from 1.8 V and up to 10 MHz,
/// and the others from 2.7 V and up to 20 MHz.
#[test]
fn the_speed_grades_are_those_of_figures_21_1_and_21_2() {
    for chip in chips() {
        let grade = |grade: &str| speed_grade(&chip, &format!("{}{grade}", chip.name));
        assert_eq!(grade("V-10PU"), [(1800, 4), (2700, 10)]);
        assert_eq!(grade("-20PU"), [(2700, 10), (4500, 20)]);
    }
}

/// The pads, which figure 1-1 and table 10-3 give for the three chips at once.
#[test]
fn the_three_chips_have_the_same_pins() {
    let last = attiny85();
    for chip in chips() {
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
