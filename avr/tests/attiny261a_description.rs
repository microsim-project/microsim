//! The descriptions of the ATtiny261A, the ATtiny461A and the ATtiny861A
//! against Microchip's ATDFs of them, the witnesses.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of doc8197C, the datasheet, that decides which.

use microsim_desc::{Chip, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn attiny261a() -> Chip {
    description("ATtiny261A")
}

fn attiny461a() -> Chip {
    description("ATtiny461A")
}

fn attiny861a() -> Chip {
    description("ATtiny861A")
}

fn chips() -> [Chip; 3] {
    [attiny261a(), attiny461a(), attiny861a()]
}

/// The ATDFs of these three have neither the pins' signals nor the packages'
/// pins, which [`the_pins_are_the_attiny861s`] checks.
#[test]
fn the_chips_differ_from_their_atdfs_only_where_the_datasheet_says_so() {
    for chip in chips() {
        let mut expected = vec![
            // Table 9-1: RESET is vector 1, of no peripheral.
            "RESET: no peripheral's".to_owned(),
        ];
        // Sections 24.1 to 24.3 give the packages by their drawing codes, and
        // the codes ending in R for tape and reel in a note.
        let quad = if chip.name == "ATtiny261A" { "MLF32" } else { "VQFN32" };
        for (code, ours, theirs) in [
            ("MU", "32M1-A", quad),
            ("MN", "32M1-A", quad),
            ("PU", "20P3", "PDIP20"),
            ("SU", "20S2", "SOIC20"),
            ("XU", "20X", "TSSOP20"),
        ] {
            let part = format!("{}-{code}", chip.name);
            match (&part[..], code) {
                ("ATtiny461A-MN" | "ATtiny861A-MN", _) => continue,
                // Section 24.2 has the ATtiny461A in a PDIP.
                ("ATtiny461A-PU", _) => {
                    expected.push(format!("part {part}: not in the ATDF"));
                    continue;
                }
                (_, "PU") => {}
                _ => expected.push(format!("ATDF has part {part}R")),
            }
            expected.push(format!("part {part}: {ours}, ATDF {theirs}"));
        }
        let packages = ["20P3", "20S2", "20X", "32M1-A"];
        expected.extend(packages.map(|name| format!("package {name}: not in the ATDF")));

        let is_pin = |line: &String| line.starts_with('P') && line.contains(": ");
        let differences = differences(&chip, &atdf(&chip.name));
        let (pins, mut differences): (Vec<_>, Vec<_>) = differences.into_iter().partition(is_pin);
        assert!(pins.iter().all(|line| line.ends_with(", not in the ATDF")), "{pins:?}");
        let signals: usize = chip.pads.iter().map(|pad| pad.functions.len()).sum();
        assert_eq!(pins.len(), signals, "{}", chip.name);
        differences.sort_unstable();
        expected.sort_unstable();
        assert_eq!(differences, expected, "{}", chip.name);
    }
}

/// The ATDF of the ATtiny861, whose successor the ATtiny861A is, has the pins'
/// signals. It agrees with tables 10-3 and 10-6 that AIN0 is on PA7 and AIN1 on
/// PA6, which figure 1-1 has the other way round.
#[test]
fn the_pins_are_the_attiny861s() {
    let is_pin = |line: &String| line.starts_with('P') && line.contains(": ");
    let differences = differences(&attiny861a(), &atdf("ATtiny861"));
    let differences: Vec<_> = differences.into_iter().filter(is_pin).collect();
    let expected = [
        // Table 10-3 names the USI's pins on port A as those on port B. The
        // description has a suffix for them, and the ATDF another function.
        "PA0: USI.DI_ALT, not in the ATDF",
        "PA0: USI.SDA_ALT, not in the ATDF",
        "PA1: USI.DO_ALT, not in the ATDF",
        "PA2: USI.USCK_ALT, not in the ATDF",
        "PA2: USI.SCL_ALT, not in the ATDF",
        // Tables 10-3 and 10-6 name the timers' signals as the ATDF does, with
        // the timer's number, which the description leaves out for every chip.
        // A leading underscore is the overline of an inverted output.
        "PA4: TC0.ICP, not in the ATDF",
        "PB0: TC1._OCA, not in the ATDF",
        "PB1: TC1.OCA, not in the ATDF",
        "PB2: TC1._OCB, not in the ATDF",
        "PB3: TC1.OCB, not in the ATDF",
        // Table 10-6: PB4 is XTAL1, PB5 XTAL2 and CLKO, and PB7 RESET.
        "PB4: CPU.XTAL1, not in the ATDF",
        "PB4: TC1._OCD, not in the ATDF",
        "PB5: CPU.XTAL2, not in the ATDF",
        "PB5: CPU.CLKO, not in the ATDF",
        "PB5: TC1.OCD, not in the ATDF",
        // Section 12.7: INT0 triggers the fault protection.
        "PB6: TC1.FAULT, not in the ATDF",
        "PB6: TC0.T, not in the ATDF",
        "PB7: RESET, not in the ATDF",
        "PA2: the ATDF's USI.SCL , not ours",
        "PA0: the ATDF's USI.SDA, not ours",
        "PA2: the ATDF's USI.USCK, not ours",
        "PA1: the ATDF's USI.DO, not ours",
        "PA0: the ATDF's USI.DI, not ours",
        "PA4: the ATDF's TC0.ICP0, not ours",
        "PB6: the ATDF's TC0.T0, not ours",
        "PB0: the ATDF's TC1.OC1AINV, not ours",
        "PB1: the ATDF's TC1.OC1A, not ours",
        "PB2: the ATDF's TC1.OC1BINV, not ours",
        "PB3: the ATDF's TC1.OC1B, not ours",
        "PB4: the ATDF's TC1.OC1DINV, not ours",
        "PB5: the ATDF's TC1.OC1D, not ours",
    ];
    assert_eq!(differences, expected);
}

/// Table 18-5 gives SUT1..0 and CKSEL3..0 as two fuses. The ATDF has one field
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

/// Tables 18-3 to 18-5: the fuse bytes' default values, extended, high and low.
/// Table 18-1: the lock bits'.
#[test]
fn the_parts_are_shipped_as_tables_18_1_to_18_5_give() {
    let expected = [("LOW", 0x62), ("HIGH", 0xDF), ("EXTENDED", 0xFF), ("LOCKBIT", 0xFF)];
    for chip in chips() {
        let bytes = chip.fuses.iter().chain(&chip.locks);
        let shipped: Vec<_> = bytes.map(|byte| (&byte.name[..], byte.shipped)).collect();
        assert_eq!(shipped, expected, "{}", chip.name);
    }
}

/// Table 18-6.
#[test]
fn the_signatures_are_those_of_table_18_6() {
    let expected = [[0x1E, 0x91, 0x0C], [0x1E, 0x92, 0x08], [0x1E, 0x93, 0x0D]];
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
            (3, "EXINT", "PCINT"),
            (4, "TC1", "COMPA"),
            (5, "TC1", "COMPB"),
            (6, "TC1", "OVF"),
            (7, "TC0", "OVF"),
            (8, "USI", "USI_START"),
            (9, "USI", "USI_OVF"),
            (10, "EEPROM", "EE_RDY"),
            (11, "AC", "ANA_COMP"),
            (12, "ADC", "ADC"),
            (13, "WDT", "WDT"),
            (14, "EXINT", "INT1"),
            (15, "TC0", "COMPA"),
            (16, "TC0", "COMPB"),
            (17, "TC0", "CAPT"),
            (18, "TC1", "COMPD"),
            (19, "TC1", "FAULT_PROTECTION"),
        ];
        assert_eq!(vectors, expected);
    }
}

/// Table 7-1: what wakes the chip from ADC noise reduction, power-down and
/// standby mode. Section 13.5.3 adds that the USI's start condition does from
/// all.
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
        for mode in ["down", "standby"] {
            assert_eq!(waking(mode), ["INT0", "PCINT", "USI_START", "WDT", "INT1"]);
        }
        let adc = ["INT0", "PCINT", "USI_START", "EE_RDY", "ADC", "WDT", "INT1"];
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

/// Section 4.5: the stack pointer starts at RAMEND, which figure 5-2 has at
/// 0x00DF, 0x015F and 0x025F. The first needs no SPH. Sections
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
        // Sections 10.3.4 and 10.3.7: both ports have eight pins.
        for port in ["A", "B"] {
            let pin = reset_of(chip, &format!("PORT{port}"), &format!("PIN{port}"));
            assert_eq!(pin, Reset { value: 0, defined: 0 });
        }
    }
}

fn reset_of(chip: &Chip, peripheral: &str, name: &str) -> Reset {
    let peripheral = chip.peripheral(peripheral).unwrap();
    peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
}

/// Table 18-7: pages of 16, 32 and 32 words. The ATDF gives the page in bytes.
#[test]
fn a_flash_page_has_the_words_of_table_18_7() {
    for (chip, words) in chips().iter().zip([16, 32, 32]) {
        assert_eq!(avr_core(chip).page_words, Some(words));
        let atdf = atdf(&chip.name);
        let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
        assert_eq!(flash.page_size, Some(2 * words));
    }
}

/// Figure 1-1: the pins of the 32-pad package marked "NC". The others have
/// none.
#[test]
fn twelve_pins_of_the_32_pad_package_are_not_connected() {
    for package in chips().iter().flat_map(|chip| &chip.packages) {
        let (unconnected, total) = if package.name == "32M1-A" { (12, 32) } else { (0, 20) };
        assert_eq!(package.unconnected.len(), unconnected, "{}", package.name);
        let used = package.pins.len() + package.supplies.len();
        assert_eq!(used + unconnected, total, "{}", package.name);
    }
}

/// Figure 19-1: from 1.8 V and 4 MHz to 10 MHz at 2.7 V and 20 MHz at 4.5 V.
#[test]
fn the_speed_grade_is_that_of_figure_19_1() {
    for chip in chips() {
        let grade = speed_grade(&chip, &format!("{}-PU", chip.name));
        assert_eq!(grade, [(1800, 4), (2700, 10), (4500, 20)]);
    }
}

/// The pads, which figure 1-1 and tables 10-3 and 10-6 give for the three chips
/// at once.
#[test]
fn the_three_chips_have_the_same_pins() {
    let last = attiny861a();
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
