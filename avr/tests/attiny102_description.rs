//! The descriptions of the ATtiny102 and 104 against Microchip's ATDFs of them,
//! the witnesses.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of doc42505D, the datasheet, that decides which.

use microsim_desc::{Chip, Function, Reset};

use crate::witness::{
    atdf, atdf_signature, avr_core, description, differences, fuse_differences, lock_differences,
    speed_grade,
};

fn chips() -> [Chip; 2] {
    ["ATtiny102", "ATtiny104"].map(description)
}

/// The ATDF of `chip`, with its names as the datasheet has them: the USART and
/// its registers with their number, the timer's signals as we call them, the
/// parts without the space that some end in, and the packages by their drawing
/// codes of chapter 26.
fn atdf_renamed(chip: &Chip) -> microsim_atdf::Device {
    let mut atdf = atdf(&chip.name);
    for module in atdf.modules.iter_mut().filter(|module| module.name == "USART") {
        for register in module.register_groups.iter_mut().flat_map(|group| &mut group.registers) {
            register.name = match &register.name[..] {
                "UDR" => "UDR0".into(),
                "UBRR" => "UBRR0".into(),
                name => name.replacen("UCSR", "UCSR0", 1),
            };
        }
    }
    for peripheral in &mut atdf.peripherals {
        if peripheral.name == "USART" {
            peripheral.name = "USART0".into();
        }
        for signal in peripheral.signals.iter_mut().filter(|_| peripheral.name == "TC0") {
            signal.group = signal.group.replacen('0', "", 1);
            if signal.function.as_deref() == Some("ALT") {
                signal.group += "_ALT";
            }
        }
    }
    for variant in &mut atdf.variants {
        variant.ordercode = variant.ordercode.trim_end().into();
        variant.package = match &variant.package[..] {
            "UDFN8" => "8MA2".into(),
            "SOIC8" => "8S1".into(),
            "SOIC14" => "TU".into(),
            package => panic!("{package}"),
        };
    }
    atdf
}

#[test]
fn the_chips_differ_from_their_atdfs_only_where_the_datasheet_says_so() {
    for chip in chips() {
        let mut differences = differences(&chip, &atdf_renamed(&chip));
        if chip.name == "ATtiny102" {
            // Figure 5-1: the ATtiny102 has no pins for these, which its ATDF
            // leaves out. The registers' sections have their bits all the same.
            let unbonded = ["PA3:", "PA4:", "PA5:", "PA6:", "PA7:", "PB0:"];
            let is_unbonded = |line: &String| unbonded.iter().any(|pad| line.starts_with(pad));
            let missing = differences.extract_if(.., |line| is_unbonded(line));
            assert!(missing.map(|line| line.ends_with(", not in the ATDF")).eq([true; 12]));
            // Table 6-1 has T0 on PB3 of both chips, and only the ATtiny104's
            // ATDF has it.
            assert_eq!(differences.pop().unwrap(), "PB3: TC0.T_ALT, not in the ATDF");
        }
        let expected = [
            // Section 19.15.4: ADCL and ADCH are a 16-bit register, which the
            // ATDF has as two.
            "ADC.ADC: the ATDF's ADCL",
            "ADC.ADC: 16 bits, ATDF 8",
            "ATDF has ADC.ADCH at 0x1A",
            // Table 13-1: RESET is vector 1, of no peripheral. The USART's have
            // the names that our kind gives them.
            "RESET: no peripheral's",
            "USART_RXS: USART0's START",
            "USART_RXC: USART0's RX",
            "USART_DRE: USART0's UDRE",
            "USART_TXC: USART0's TX",
            // Section 20.3.4.1: the serial number follows the signature, and
            // figure 9-1 and the ATDF end the section before it.
            "memory mapped_device_id: not in the ATDF",
            // Table 6-1: CLKI, which we call XTAL1 as on the other chips, RESET
            // and CLKO.
            "PA0: CPU.XTAL1, not in the ATDF",
            "PA2: RESET, not in the ATDF",
            "PB1: CPU.CLKO, not in the ATDF",
        ];
        assert_eq!(differences, expected, "{}", chip.name);
    }
}

/// Table 6-1.
#[test]
fn the_pads_have_the_functions_of_table_6_1() {
    let expected = [
        ("PA0", vec!["ADC.ADC0", "AC.AIN0", "TC0.T", "CPU.XTAL1"]),
        ("PA1", vec!["ADC.ADC1", "AC.AIN1", "TC0.OCB"]),
        ("PA2", vec!["RESET"]),
        ("PA3", vec!["TC0.OCA_ALT"]),
        ("PA4", vec!["TC0.ICP_ALT"]),
        ("PA5", vec!["ADC.ADC2", "TC0.OCB_ALT"]),
        ("PA6", vec!["ADC.ADC3"]),
        ("PA7", vec![]),
        ("PB0", vec!["ADC.ADC4"]),
        ("PB1", vec!["ADC.ADC5", "TC0.OCA", "EXINT.INT0", "CPU.CLKO", "USART0.XCK"]),
        ("PB2", vec!["ADC.ADC6", "TC0.ICP", "USART0.TXD"]),
        ("PB3", vec!["ADC.ADC7", "AC.ACO", "USART0.RXD", "TC0.T_ALT"]),
    ];
    for chip in chips() {
        assert_eq!(chip.pads.len(), 12);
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

/// Table 20-5 has the configuration byte, and table 20-1 the lock bits.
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

/// Table 20-7.
#[test]
fn the_signatures_are_those_of_table_20_7() {
    for (chip, low) in chips().iter().zip([0x0C, 0x0B]) {
        assert_eq!(avr_core(chip).signature, [0x1E, 0x90, low], "{}", chip.name);
        assert_eq!(avr_core(chip).signature, atdf_signature(&atdf(&chip.name)));
    }
}

/// Table 13-1: the vectors and their numbers, from 1 for RESET, a word apart.
/// The family file takes 1 away, so they are the vectors' indices.
#[test]
fn interrupts_are_the_vectors_of_table_13_1() {
    for chip in chips() {
        assert_eq!(avr_core(&chip).vector_words, 1);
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
            (5, "TC0", "CAPT"),
            (6, "TC0", "OVF"),
            (7, "TC0", "COMPA"),
            (8, "TC0", "COMPB"),
            (9, "AC", "ANA_COMP"),
            (10, "WDT", "WDT"),
            (11, "VLM", "VLM"),
            (12, "ADC", "ADC"),
            (13, "USART0", "START"),
            (14, "USART0", "RX"),
            (15, "USART0", "UDRE"),
            (16, "USART0", "TX"),
        ];
        assert_eq!(vectors, expected, "{}", chip.name);
    }
}

/// Table 11-1: what wakes the chip from the sleep modes other than idle.
/// Section 15.12.5 adds the USART's start frame detector, which the table does
/// not have.
#[test]
fn the_interrupts_wake_the_chip_as_in_table_11_1() {
    for chip in chips() {
        let waking = |mode: &str| -> Vec<&str> {
            let interrupts = chip.peripherals.iter().flat_map(|p| &p.interrupts);
            let mut waking: Vec<_> =
                interrupts.filter(|i| i.wakeup.iter().any(|w| w == mode)).collect();
            waking.sort_by_key(|interrupt| interrupt.number);
            waking.iter().map(|interrupt| &interrupt.name[..]).collect()
        };
        let deep = ["INT0", "PCINT0", "PCINT1", "WDT", "START", "RX"];
        assert_eq!(waking("down"), deep);
        assert_eq!(waking("instant_standby"), deep);
        let adc = ["INT0", "PCINT0", "PCINT1", "WDT", "VLM", "ADC", "START", "RX"];
        assert_eq!(waking("adc"), adc);
    }
}

/// Section 11.6.2: each bit of PRR stops a peripheral's clock when set, and all
/// are 0 after reset. The ATDF has the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    for chip in chips() {
        let atdf = atdf(&chip.name);
        let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
        let prr = registers.iter().find(|r| r.name == "PRR").unwrap();
        let expected = [("USART0", 2, "PRUSART"), ("ADC", 1, "PRADC"), ("TC0", 0, "PRTIM0")];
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

/// Section 8.12.2 and figure 9-1: SP starts at RAMEND, 0x5F. Section 10.7.3:
/// CLKPS starts as 0011. Section 10.7.2: OSCCAL is the chip's calibration.
/// Section 14.5.5: port B has four pins. Section 15.12.2: UDR0 starts empty.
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
        assert_eq!(reset_of("USART0", "UCSR0A"), Reset { value: 0x20, defined: 0xFF });
    }
}

/// Table 20-3: pages of 8 words. The ATDFs have pages of 0x80 bytes.
#[test]
fn a_flash_page_has_8_words() {
    for chip in chips() {
        assert_eq!(avr_core(&chip).page_words, Some(8));
        let atdf = atdf(&chip.name);
        let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
        assert_eq!(flash.page_size, Some(0x80));
    }
}

/// Figure 22-1: 4 MHz at 1.8 V, 8 MHz at 2.7 V and 12 MHz at 4.5 V.
#[test]
fn the_speed_grades_are_those_of_figure_22_1() {
    for chip in chips() {
        for part in &chip.parts {
            let grade = speed_grade(&chip, &part.name);
            assert_eq!(grade, [(1800, 4), (2700, 8), (4500, 12)], "{}", part.name);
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
