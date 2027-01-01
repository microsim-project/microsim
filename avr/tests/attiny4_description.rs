//! The descriptions of the ATtiny4, 5, 9 and 10 against Microchip's ATDFs of
//! them, the witnesses.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of DS40002060A, the datasheet, that decides which.

use microsim_desc::{Chip, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn chips() -> [Chip; 4] {
    ["ATtiny4", "ATtiny5", "ATtiny9", "ATtiny10"].map(description)
}

/// Section 4.1: the ATtiny5 and the ATtiny10 have an ADC.
fn has_adc(chip: &Chip) -> bool {
    ["ATtiny5", "ATtiny10"].contains(&&chip.name[..])
}

#[test]
fn the_chips_differ_from_their_atdfs_only_where_the_datasheet_says_so() {
    for chip in chips() {
        let expected = [
            // Table 10-1: RESET is vector 1, of no peripheral.
            "RESET: no peripheral's",
            // Section 11.3.1: CLKI, which we call XTAL1 as on the other chips,
            // ICP0 and RESET.
            "PB1: CPU.XTAL1, not in the ATDF",
            "PB1: TC0.ICP, not in the ATDF",
            "PB3: RESET, not in the ATDF",
        ];
        assert_eq!(differences(&chip, &atdf(&chip.name)), expected, "{}", chip.name);
    }
}

/// Table 16-6 and table 16-1.
#[test]
fn the_configuration_and_the_lock_bits_are_the_atdfs() {
    for chip in chips() {
        let atdf = atdf(&chip.name);
        assert_eq!(fuse_differences(&chip, &atdf), [""; 0]);
        assert_eq!(lock_differences(&chip, &atdf), [""; 0]);
        let bytes = chip.fuses.iter().chain(&chip.locks);
        let shipped: Vec<_> = bytes.map(|byte| (&byte.name[..], byte.shipped)).collect();
        assert_eq!(shipped, [("BYTE0", 0xFF), ("LOCKBIT", 0xFF)]);
    }
}

/// Table 16-8.
#[test]
fn the_signatures_are_those_of_table_16_8() {
    let expected = [[0x8F, 0x0A], [0x8F, 0x09], [0x90, 0x08], [0x90, 0x03]];
    for (chip, [high, low]) in chips().iter().zip(expected) {
        assert_eq!(avr_core(chip).signature, [0x1E, high, low], "{}", chip.name);
        assert_eq!(avr_core(chip).signature, atdf_signature(&atdf(&chip.name)));
    }
}

/// Table 10-1: the vectors and their numbers, from 1 for RESET, a word apart.
/// The family file takes 1 away, so they are the vectors' indices.
#[test]
fn interrupts_are_the_vectors_of_table_10_1() {
    for chip in chips() {
        assert_eq!(avr_core(&chip).vector_words, 1);
        let vector = |p: &microsim_desc::Peripheral| {
            let name = p.name.clone();
            let vectors = p.interrupts.iter();
            vectors.map(move |i| (i.number + 1, name.clone(), i.name.clone())).collect::<Vec<_>>()
        };
        let mut vectors: Vec<_> = chip.peripherals.iter().flat_map(vector).collect();
        vectors.sort_unstable();
        let mut expected = vec![
            (2, "EXINT", "INT0"),
            (3, "EXINT", "PCINT0"),
            (4, "TC0", "CAPT"),
            (5, "TC0", "OVF"),
            (6, "TC0", "COMPA"),
            (7, "TC0", "COMPB"),
            (8, "AC", "ANA_COMP"),
            (9, "WDT", "WDT"),
            (10, "VLM", "VLM"),
        ];
        // Note 1 of the table: the ADC is in the ATtiny5 and 10 only.
        if has_adc(&chip) {
            expected.push((11, "ADC", "ADC"));
        }
        let expected: Vec<_> =
            expected.into_iter().map(|(n, p, i)| (n, p.to_string(), i.to_string())).collect();
        assert_eq!(vectors, expected, "{}", chip.name);
    }
}

/// Table 8-1: what wakes the chip from the sleep modes other than idle.
#[test]
fn the_interrupts_wake_the_chip_as_in_table_8_1() {
    for chip in chips() {
        let waking = |mode: &str| -> Vec<&str> {
            let interrupts = chip.peripherals.iter().flat_map(|p| &p.interrupts);
            let mut waking: Vec<_> =
                interrupts.filter(|i| i.wakeup.iter().any(|w| w == mode)).collect();
            waking.sort_by_key(|interrupt| interrupt.number);
            waking.iter().map(|interrupt| &interrupt.name[..]).collect()
        };
        assert_eq!(waking("down"), ["INT0", "PCINT0", "WDT"]);
        assert_eq!(waking("instant_standby"), ["INT0", "PCINT0", "WDT"]);
        let adc = ["INT0", "PCINT0", "WDT", "VLM", "ADC"];
        assert_eq!(waking("adc"), adc[..if has_adc(&chip) { 5 } else { 4 }]);
    }
}

/// Section 8.4.2: each bit of PRR stops a peripheral's clock when set, and both
/// are 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    for chip in chips() {
        let atdf = atdf(&chip.name);
        let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
        let prr = registers.iter().find(|r| r.name == "PRR").unwrap();
        let bits = [("TC0", 0, "PRTIM0"), ("ADC", 1, "PRADC")];
        let expected = &bits[..if has_adc(&chip) { 2 } else { 1 }];
        for &(peripheral, bit, name) in expected {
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

/// Section 5.8.2 and figure 6-1: SP starts at RAMEND, 0x5F. Section 7.5.3:
/// CLKPS starts as 0011. Section 7.5.2: OSCCAL is the chip's calibration.
/// Section 11.4.5: port B has four pins.
#[test]
fn registers_reset_to_the_values_of_their_sections() {
    for chip in chips() {
        let reset_of = |peripheral: &str, name: &str| {
            let peripheral = chip.peripheral(peripheral).unwrap();
            peripheral.registers.iter().find(|r| r.name == name).unwrap().reset
        };
        assert_eq!(reset_of("CPU", "SP"), Reset { value: 0x005F, defined: 0xFFFF });
        assert_eq!(reset_of("CPU", "CLKPSR"), Reset { value: 3, defined: 0xFF });
        assert_eq!(reset_of("CPU", "OSCCAL"), Reset { value: 0, defined: 0 });
        assert_eq!(reset_of("PORTB", "PINB"), Reset { value: 0, defined: 0xF0 });
    }
}

/// Tables 16-3 and 16-4: pages of 8 words. The ATDF has pages of 0x80 bytes.
#[test]
fn a_flash_page_has_8_words() {
    for chip in chips() {
        assert_eq!(avr_core(&chip).page_words, Some(8));
        let atdf = atdf(&chip.name);
        let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
        assert_eq!(flash.page_size, Some(0x80));
    }
}

/// Figure 17-1: 4 MHz at 1.8 V, 8 MHz at 2.7 V and 12 MHz at 4.5 V. Figure 1-1
/// of appendix A, 8127D, for the parts up to 125 °C: "linear between 1.8V < VCC
/// < 4.5V", from 4 MHz to 10 MHz.
#[test]
fn the_speed_grades_are_those_of_figure_17_1_and_of_appendix_a() {
    for chip in chips() {
        for part in &chip.parts {
            let grade = speed_grade(&chip, &part.name);
            if part.name.ends_with("-TS8R") {
                assert_eq!(grade, [(1800, 4), (4500, 10)], "{}", part.name);
            } else {
                assert_eq!(grade, [(1800, 4), (2700, 8), (4500, 12)], "{}", part.name);
            }
        }
    }
}

/// The whole descriptions are checked against the datasheet.
#[test]
fn everything_is_checked() {
    for chip in chips() {
        assert_eq!(chip.unchecked(), [""; 0]);
    }
}
