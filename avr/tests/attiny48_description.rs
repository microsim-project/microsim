//! The descriptions of the ATtiny48 and the ATtiny88 against Microchip's ATDFs
//! of them, the witnesses.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of doc8008H, the datasheet, that decides which.

use microsim_desc::{Chip, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn attiny48() -> Chip {
    description("ATtiny48")
}

fn attiny88() -> Chip {
    description("ATtiny88")
}

fn chips() -> [Chip; 2] {
    [attiny48(), attiny88()]
}

#[test]
fn the_chips_differ_from_their_atdfs_only_where_the_datasheet_says_so() {
    for chip in chips() {
        let ccu = format!("part {}-CCU: 32CC1, ATDF UFBGA32", chip.name);
        let expected = [
            // Section 18.6.1 and chapter 24: DWDR, at 0x51.
            "CPU.DWDR: not in the ATDF",
            // The register summary, chapter 24, names SPL and SPH. Section
            // 4.9.1 has them as the two bytes of SP.
            "CPU.SP: the ATDF's SPL",
            "CPU.SP: 16 bits, ATDF 8",
            // Section 5.4.1 speaks of EEARH and EEARL, and EEAR as a whole.
            // Only EEARL has bits.
            "EEPROM.EEAR: the ATDF's EEARL",
            "ATDF has CPU.SPH at 0x5E",
            // Table 9-1: RESET is vector 1, of no peripheral.
            "RESET: no peripheral's",
            // Table 9-1: ANA_COMP.
            "ANALOG_COMP: AC's ANA_COMP",
            // Table 10-5: PB0 is CLKO, the divided system clock output, PB2
            // OC1B, which the ATDF has on PB3, and PB6 CLKI.
            "PB0: CPU.CLKO, not in the ATDF",
            "PB2: TC1.OCB, not in the ATDF",
            "PB6: CPU.XTAL1, not in the ATDF",
            // Table 10-8 and figure 1-1: SDA is PC4 and SCL PC5, which the ATDF
            // has a pin further. PC6 is RESET.
            "PC4: TWI.SDA, not in the ATDF",
            "PC5: TWI.SCL, not in the ATDF",
            "PC6: RESET, not in the ATDF",
            "PB3: the ATDF's TC1.OCB, not ours",
            "PC6: the ATDF's TWI.SCL, not ours",
            "PC5: the ATDF's TWI.SDA, not ours",
            // Section 26.1: the drawing code is 32CC1.
            &ccu[..],
            "ATDF has package UFBGA",
            "package 32CC1: not in the ATDF",
        ];
        assert_eq!(differences(&chip, &atdf(&chip.name)), expected, "{}", chip.name);
    }
}

/// Table 20-5 gives SUT1..0 and CKSEL1..0 as two fuses, with bits 3 and 2 of
/// the low byte unused and 1. The ATDF has one field of six bits, and those two
/// bits as 0.
#[test]
fn the_fuses_and_lock_bits_differ_from_the_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        "fuse LOW: shipped 0x6E, ATDF Some(98)",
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

/// Tables 20-3 to 20-5: the fuse bytes' default values, low, high and extended.
/// Table 20-1: the lock bits'.
#[test]
fn the_parts_are_shipped_as_tables_20_1_to_20_5_give() {
    let expected = [("LOW", 0x6E), ("HIGH", 0xDF), ("EXTENDED", 0xFF), ("LOCKBIT", 0xFF)];
    for chip in chips() {
        let bytes = chip.fuses.iter().chain(&chip.locks);
        let shipped: Vec<_> = bytes.map(|byte| (&byte.name[..], byte.shipped)).collect();
        assert_eq!(shipped, expected, "{}", chip.name);
    }
}

/// Table 20-6.
#[test]
fn the_signatures_are_those_of_table_20_6() {
    let expected = [[0x1E, 0x92, 0x09], [0x1E, 0x93, 0x11]];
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
            (17, "ADC", "ADC"),
            (18, "EEPROM", "EE_RDY"),
            (19, "AC", "ANA_COMP"),
            (20, "TWI", "TWI"),
        ];
        assert_eq!(vectors, expected);
    }
}

/// Table 7-1: what wakes the chip from ADC noise reduction and power-down mode.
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
        let down = ["INT0", "INT1", "PCINT0", "PCINT1", "PCINT2", "PCINT3", "WDT", "TWI"];
        assert_eq!(waking("down"), down);
        let mut adc = down.to_vec();
        adc.splice(7..7, ["ADC", "EE_RDY"]);
        assert_eq!(waking("adc"), adc);
    }
}

/// Section 7.4.3: each bit of PRR stops a peripheral's clock when set, and all
/// are 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    for chip in chips() {
        let atdf = atdf(&chip.name);
        let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
        let prr = registers.iter().find(|r| r.name == "PRR").unwrap();
        let expected = [
            ("TWI", 7, "PRTWI"),
            ("TC0", 5, "PRTIM0"),
            ("TC1", 3, "PRTIM1"),
            ("SPI", 2, "PRSPI"),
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
}

/// Section 4.9.1: the stack pointer starts at RAMEND, which table 5-2 has at
/// 0x01FF and 0x02FF. Section 5.4.1: EEAR is undefined, but for the two bits
/// that 64 bytes do not need, which read as zero.
#[test]
fn sp_starts_at_the_end_of_sram_and_eear_is_undefined() {
    for (chip, sp) in chips().iter().zip([0x01FF, 0x02FF]) {
        assert_eq!(reset_of(chip, "CPU", "SP"), Reset { value: sp, defined: 0xFFFF });
        assert_eq!(reset_of(chip, "EEPROM", "EEAR"), Reset { value: 0, defined: 0xC0 });
        // Section 10.4.5: port A has four pins.
        assert_eq!(reset_of(chip, "PORTA", "PINA"), Reset { value: 0, defined: 0xF0 });
    }
}

fn reset_of(chip: &Chip, peripheral: &str, name: &str) -> Reset {
    let peripheral = chip.peripheral(peripheral).unwrap();
    peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
}

/// Table 21-1: pages of 32 words. The ATDF gives the page in bytes.
#[test]
fn a_flash_page_has_32_words() {
    for chip in chips() {
        assert_eq!(avr_core(&chip).page_words, Some(32));
        let atdf = atdf(&chip.name);
        let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
        assert_eq!(flash.page_size, Some(64));
    }
}

/// Section 22.3 and figure 22-1.
#[test]
fn the_speed_grades_are_those_of_section_22_3() {
    for chip in chips() {
        let grade = speed_grade(&chip, &format!("{}-PU", chip.name));
        assert_eq!(grade, [(1800, 4), (2700, 8), (4500, 12)]);
    }
}

/// The packages and pads, which figure 1-1 and tables 1-1, 10-3, 10-5, 10-8 and
/// 10-11 give for both chips at once.
#[test]
fn the_two_chips_have_the_same_pins() {
    let [first, last] = chips();
    assert_eq!(first.packages, last.packages);
    assert_eq!(first.pads, last.pads);
}

/// The whole description is checked against the datasheet.
#[test]
fn everything_is_checked() {
    for chip in chips() {
        assert_eq!(chip.unchecked(), [""; 0], "{}", chip.name);
    }
}
