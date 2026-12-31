//! The descriptions of the ATtiny441 and the ATtiny841 against Microchip's
//! ATDFs of them, the witnesses.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of doc8495H, the datasheet, that decides which.

use microsim_desc::{Chip, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn attiny441() -> Chip {
    description("ATtiny441")
}

fn attiny841() -> Chip {
    description("ATtiny841")
}

fn chips() -> [Chip; 2] {
    [attiny441(), attiny841()]
}

#[test]
fn the_chips_differ_from_their_atdfs_only_where_the_datasheet_says_so() {
    let mut expected: Vec<String> = [
        // Section 21.6.1 and chapter 27: DWDR, at 0x47.
        "CPU.DWDR: not in the ATDF",
        // Table 9-1: RESET is vector 1, of no peripheral.
        "RESET: no peripheral's",
        // Table 9-1 names the vector SPI. The description has the name that
        // the other chips' have.
        "SPI: SPI's STC",
        // Tables 17-6 and 18-16: the SPI's pins and TXD0 and RXD0 have an
        // alternative location. The ATDF has the same signal on
        // two pins, and the description a suffix for them.
        "PA0: SPI.MISO_ALT, not in the ATDF",
        "PA1: SPI.MOSI_ALT, not in the ATDF",
        "PA2: SPI.SS_ALT, not in the ATDF",
        "PA3: SPI.SCK_ALT, not in the ATDF",
        "PA7: USART0.TXD_ALT, not in the ATDF",
        "PB2: USART0.RXD_ALT, not in the ATDF",
        "PA0: the ATDF's SPI.MISO, not ours",
        "PA1: the ATDF's SPI.MOSI, not ours",
        "PA2: the ATDF's SPI.SS, not ours",
        "PA3: the ATDF's SPI.SCK, not ours",
        "PA7: the ATDF's USART0.TXD, not ours",
        "PB2: the ATDF's USART0.RXD, not ours",
        // Tables 10-3 and 10-5 name the timers' signals with the timer's
        // number, which the description leaves out for every chip.
        "PA3: TC0.T, not in the ATDF",
        "PA4: TC1.T, not in the ATDF",
        "PA5: TC2.T, not in the ATDF",
        "PA7: TC1.ICP, not in the ATDF",
        "PB2: TC2.ICP, not in the ATDF",
        "PA7: the ATDF's TC1.ICP1, not ours",
        "PB2: the ATDF's TC2.ICP2, not ours",
        // Table 10-5 and figures 1-1 and 1-2: ADC11 is on PB0 and ADC10 on PB1.
        "PB0: ADC.ADC11, not in the ATDF",
        "PB1: ADC.ADC10, not in the ATDF",
        "PB0: the ATDF's ADC.ADC10, not ours",
        "PB1: the ATDF's ADC.ADC11, not ours",
        // Table 10-5: PB0 is XTAL1, PB1 XTAL2, PB2 the system clock output and
        // PB3 RESET.
        "PB0: CPU.XTAL1, not in the ATDF",
        "PB1: CPU.XTAL2, not in the ATDF",
        "PB2: CPU.CLKO, not in the ATDF",
        "PB3: RESET, not in the ATDF",
    ]
    .map(str::to_owned)
    .to_vec();
    // Section 12.12.4: TOCC0 to TOCC7 are the pin multiplexer's, which has the
    // outputs of any timer on them. The ATDF gives each timer all of them, and
    // all of the clock inputs. It has each of Timer/Counter0's as TOCC0.
    let pins = ["PA1", "PA2", "PA3", "PA4", "PA5", "PA6", "PA7", "PB2"];
    for (n, pin) in pins.iter().enumerate() {
        expected.push(format!("{pin}: TOCPM.TOCC{n}, not in the ATDF"));
        for (timer, theirs) in [(0, 0), (1, n), (2, n)] {
            expected.push(format!("{pin}: the ATDF's TC{timer}.TOCC{theirs}, not ours"));
        }
    }
    for (n, pin) in ["PA3", "PA4", "PA5"].iter().enumerate() {
        for timer in 0..3 {
            expected.push(format!("{pin}: the ATDF's TC{timer}.T{n}, not ours"));
        }
    }
    expected.sort_unstable();
    for chip in chips() {
        let mut differences = differences(&chip, &atdf(&chip.name));
        differences.sort_unstable();
        assert_eq!(differences, expected, "{}", chip.name);
    }
}

/// Table 23-5 gives SUT and CKSEL3..0 as two fuses. The ATDF has one field of
/// five bits.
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

/// Tables 23-3 to 23-5: the fuse bytes' default values, low, high and extended.
/// Table 23-1: the lock bits'.
#[test]
fn the_parts_are_shipped_as_tables_23_1_to_23_5_give() {
    let expected = [("LOW", 0x62), ("HIGH", 0xDF), ("EXTENDED", 0xFF), ("LOCKBIT", 0xFF)];
    for chip in chips() {
        let bytes = chip.fuses.iter().chain(&chip.locks);
        let shipped: Vec<_> = bytes.map(|byte| (&byte.name[..], byte.shipped)).collect();
        assert_eq!(shipped, expected, "{}", chip.name);
    }
}

/// Table 23-7.
#[test]
fn the_signatures_are_those_of_table_23_7() {
    let expected = [[0x1E, 0x92, 0x15], [0x1E, 0x93, 0x15]];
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
            (13, "AC", "ANA_COMP0"),
            (14, "ADC", "ADC"),
            (15, "EEPROM", "EE_RDY"),
            (16, "AC", "ANA_COMP1"),
            (17, "TC2", "CAPT"),
            (18, "TC2", "COMPA"),
            (19, "TC2", "COMPB"),
            (20, "TC2", "OVF"),
            (21, "SPI", "STC"),
            (22, "USART0", "START"),
            (23, "USART0", "RX"),
            (24, "USART0", "UDRE"),
            (25, "USART0", "TX"),
            (26, "USART1", "START"),
            (27, "USART1", "RX"),
            (28, "USART1", "UDRE"),
            (29, "USART1", "TX"),
            (30, "TWI", "TWI_SLAVE"),
        ];
        assert_eq!(vectors, expected);
    }
}

/// Table 7-1: what wakes the chip from ADC noise reduction, power-down and
/// standby mode. USARTn_RXS is the start frame detector's, with which
/// USARTn_RXC wakes the chip too (table 18-15).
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
        let down = ["INT0", "PCINT0", "PCINT1", "WDT", "START", "RX", "START", "RX", "TWI_SLAVE"];
        assert_eq!(waking("down"), down);
        assert_eq!(waking("standby"), down);
        let adc = [
            "INT0",
            "PCINT0",
            "PCINT1",
            "WDT",
            "ADC",
            "EE_RDY",
            "START",
            "RX",
            "START",
            "RX",
            "TWI_SLAVE",
        ];
        assert_eq!(waking("adc"), adc);
    }
}

/// Section 7.4.2: each bit of PRR stops a peripheral's clock when set, and all
/// are 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    for chip in chips() {
        let atdf = atdf(&chip.name);
        let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
        let prr = registers.iter().find(|r| r.name == "PRR").unwrap();
        let expected = [
            ("TWI", 7, "PRTWI"),
            ("USART1", 6, "PRUSART1"),
            ("USART0", 5, "PRUSART0"),
            ("SPI", 4, "PRSPI"),
            ("TC2", 3, "PRTIM2"),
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
}

/// Section 4.8.2: the stack pointer starts at RAMEND, which table 5-2 has at
/// 0x01FF and 0x02FF. Sections 5.4.1 and 5.4.2: EEAR is undefined, and its
/// bits read as zero that the EEPROM's size leaves over.
#[test]
fn sp_starts_at_the_end_of_sram_and_eear_is_undefined() {
    for (chip, (end, eear)) in chips().iter().zip([(0x01FF, 0xFF00), (0x02FF, 0xFE00)]) {
        assert_eq!(reset_of(chip, "CPU", "SP"), Reset { value: end, defined: 0xFFFF });
        assert_eq!(reset_of(chip, "EEPROM", "EEAR"), Reset { value: 0, defined: eear });
        // Section 10.4.6: port B has four pins.
        assert_eq!(reset_of(chip, "PORTB", "PINB"), Reset { value: 0, defined: 0xF0 });
    }
}

/// Section 15.1.1: ACD1 is set after reset, so that the second comparator is
/// off, and section 14.1.1 has ACD0 clear.
#[test]
fn the_second_comparator_starts_turned_off() {
    for chip in chips() {
        for (register, acd) in [("ACSR0A", 0), ("ACSR1A", 0x80)] {
            let expected = Reset { value: acd, defined: 0xDF };
            assert_eq!(reset_of(&chip, "AC", register), expected);
        }
    }
}

fn reset_of(chip: &Chip, peripheral: &str, name: &str) -> Reset {
    let peripheral = chip.peripheral(peripheral).unwrap();
    peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
}

/// Table 24-1: pages of 8 words.
/// Section 22.4.2: an erase takes four of them. The ATDF gives the page in
/// bytes.
#[test]
fn a_flash_page_has_eight_words_and_an_erase_four_pages() {
    for chip in chips() {
        assert_eq!(avr_core(&chip).page_words, Some(8));
        assert_eq!(avr_core(&chip).spm_erase_pages, 4);
        let atdf = atdf(&chip.name);
        let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
        assert_eq!(flash.page_size, Some(16));
    }
}

/// Figure 1-2: the pins of the QFN packages marked "DNC", do not connect. The
/// SOIC has none.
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

/// The datasheet's front page and figures 25-1 and 25-7.
#[test]
fn the_speed_grades_are_those_of_the_front_page() {
    let points = [(1700, 2), (1800, 4), (2700, 10), (4500, 16)];
    for chip in chips() {
        assert_eq!(speed_grade(&chip, &format!("{}-SSU", chip.name)), points);
    }
}

/// Figures 1-1 and 1-2 and tables 10-3 and 10-5 give the packages and pads, and
/// sections 25.1 and 25.2 the same values, for the two chips.
#[test]
fn the_two_chips_have_the_same_pins_and_parameters() {
    let [ours, theirs] = chips();
    assert_eq!(ours.packages, theirs.packages);
    assert_eq!(ours.pads, theirs.pads);
    assert_eq!(ours.parameters, theirs.parameters);
}

/// The whole description is checked against the datasheet.
#[test]
fn everything_is_checked() {
    for chip in chips() {
        assert_eq!(chip.unchecked(), [""; 0], "{}", chip.name);
    }
}
