//! The ATmega328P's and 168P's descriptions against Microchip's ATDFs of
//! them, the witnesses. Every difference is a mistake in one of the two, and
//! is listed here with the section of the datasheet that decides which:
//! DS40002061B for the 328P and DS40002065A for the 168P.

use microsim_chipdesc::{Chip, Reset};

const KINDS: [&str; 13] = [
    "ac",
    "adc",
    "cpu",
    "eeprom",
    "exint",
    "port",
    "spi",
    "tc16",
    "tc8",
    "tc8_async",
    "twi",
    "usart",
    "wdt",
];

/// A chip's description, as the crate's files give it, such as
/// `"atmega328p"`'s.
fn description(chip: &str) -> Chip {
    let directory = concat!(env!("CARGO_MANIFEST_DIR"), "/chips/atmega48");
    let read = |name: &str| std::fs::read_to_string(format!("{directory}/{name}.toml")).unwrap();
    let kinds: Vec<(&str, String)> = KINDS.iter().map(|&kind| (kind, read(kind))).collect();
    let kinds: Vec<(&str, &str)> = kinds.iter().map(|(name, text)| (*name, &text[..])).collect();
    microsim_chipdesc::load(&read("family"), &kinds, &read(chip))
        .unwrap_or_else(|error| panic!("{error}"))
}

/// Microchip's ATDF of a chip, such as `"ATmega328P"`.
fn atdf(chip: &str) -> microsim_atdf::Device {
    let path = format!("{}/atdf/{chip}.atdf", env!("CARGO_MANIFEST_DIR"));
    microsim_atdf::parse(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// Every way the description and the ATDF differ, one line each.
fn differences(chip: &Chip, atdf: &microsim_atdf::Device) -> Vec<String> {
    let mut differences = Vec::new();

    let ours: Vec<(String, &microsim_chipdesc::Register)> = chip
        .peripherals
        .iter()
        .flat_map(|p| p.registers.iter().map(move |r| (format!("{}.{}", p.name, r.name), r)))
        .chain(chip.shared.iter().map(|s| (s.register.name.clone(), &s.register)))
        .collect();
    let theirs = atdf.registers("data");
    for (name, register) in &ours {
        let Some(their) = theirs.iter().find(|t| t.address == register.address) else {
            differences.push(format!("{name}: not in the ATDF"));
            continue;
        };
        if their.register.name != register.name {
            differences.push(format!("{name}: the ATDF's {}", their.register.name));
        }
        if their.register.size * 8 != register.size {
            differences.push(format!(
                "{name}: {} bits, ATDF {}",
                register.size,
                their.register.size * 8
            ));
        }
        if let Some(initial) = their.register.initial {
            let all = Reset { value: initial, defined: (1 << register.size) - 1 };
            if all != register.reset {
                differences.push(format!("{name}: reset {:?}, ATDF {initial:#X}", register.reset));
            }
        }
    }
    for their in &theirs {
        if !ours.iter().any(|(_, r)| r.address == their.address) {
            differences.push(format!(
                "ATDF has {}.{} at {:#X}",
                their.peripheral.name, their.register.name, their.address
            ));
        }
    }

    for interrupt in &atdf.interrupts {
        let owner = chip.peripherals.iter().find_map(|p| {
            let ours = p.interrupts.iter().find(|i| i.number == interrupt.index)?;
            Some((&p.name, &ours.name))
        });
        match owner {
            None => differences.push(format!("{}: no peripheral's", interrupt.name)),
            Some((_, name))
                if interrupt.name == *name || interrupt.name.ends_with(&format!("_{name}")) => {}
            Some((peripheral, name)) => {
                differences.push(format!("{}: {peripheral}'s {name}", interrupt.name))
            }
        }
    }

    for memory in &chip.memories {
        let segment = atdf.address_space(&memory.space).and_then(|space| {
            space.segments.iter().find(|s| s.start == memory.start && Some(s.size) == memory.size)
        });
        if segment.is_none() {
            differences.push(format!("memory {}: not in the ATDF", memory.name));
        }
    }

    let mut atdf_functions: Vec<(String, String)> = Vec::new();
    for peripheral in &atdf.peripherals {
        for signal in peripheral.signals.iter().filter(|s| s.group != "P") {
            let index = signal.index.map(|i| i.to_string()).unwrap_or_default();
            let function = format!("{}.{}{index}", peripheral.name, signal.group);
            atdf_functions.push((signal.pad.clone(), function));
        }
    }
    for pad in &chip.pads {
        for function in &pad.functions {
            let function = match &function.peripheral {
                Some(peripheral) => format!("{peripheral}.{}", function.signal),
                None => function.signal.clone(),
            };
            if !atdf_functions.contains(&(pad.name.clone(), function.clone())) {
                differences.push(format!("{}: {function}, not in the ATDF", pad.name));
            }
        }
    }
    for (pad, function) in &atdf_functions {
        let ours = chip.pad(pad).is_some_and(|pad| {
            pad.functions.iter().any(|f| {
                f.peripheral.as_ref().map(|p| format!("{p}.{}", f.signal)).as_ref()
                    == Some(function)
            })
        });
        if !ours {
            differences.push(format!("{pad}: the ATDF's {function}, not ours"));
        }
    }
    differences
}

/// Where a description and its ATDF differ, and why the description is
/// right. The 328P and 168P differ from their ATDFs in the same ways, and
/// DS40002065A gives the 168P the same tables as DS40002061B the 328P, but for
/// the vectors, its table 12-4.
const DIFFERENCES: &[&str] = &[
    // Table 12-6: RESET is vector 1, of no peripheral.
    "RESET: no peripheral's",
    // Table 14-3 and section 14.3.1: the divided system clock output is CLKO,
    // with the letter O. The ATDF gives it as signal CLK with index 0.
    "PB0: CPU.CLKO, not in the ATDF",
    // Table 14-6 and section 14.3.2: PC6 is the reset pin unless the RSTDISBL
    // fuse is programmed. The ATDF does not list it.
    "PC6: RESET, not in the ATDF",
    "PB0: the ATDF's CPU.CLK0, not ours",
];

#[test]
fn the_328p_differs_from_its_atdf_only_where_the_datasheet_says_so() {
    assert_eq!(differences(&description("atmega328p"), &atdf("ATmega328P")), DIFFERENCES);
}

#[test]
fn the_168p_differs_from_its_atdf_only_where_the_datasheet_says_so() {
    assert_eq!(differences(&description("atmega168p"), &atdf("ATmega168P")), DIFFERENCES);
}

#[test]
fn everything_in_the_descriptions_is_checked() {
    for chip in ["atmega328p", "atmega168p"] {
        let unchecked = description(chip).unchecked();
        assert!(unchecked.is_empty(), "{chip}: {unchecked:?}");
    }
}

/// DS40002061B table 2-1 and DS40002065A table 2-1: the 328P's and 168P's
/// flash, SRAM and EEPROM, with SRAM after the registers, figure 8-3.
#[test]
fn the_memories_are_those_of_table_2_1() {
    for (chip, flash, sram, eeprom) in
        [("atmega328p", 0x8000, 0x0800, 0x0400), ("atmega168p", 0x4000, 0x0400, 0x0200)]
    {
        let chip = description(chip);
        let size = |name: &str| {
            let memory = chip.memories.iter().find(|m| m.name == name).unwrap();
            (memory.start, memory.size.unwrap())
        };
        assert_eq!(size("flash"), (0, flash), "{}", chip.name);
        assert_eq!(size("sram"), (0x0100, sram), "{}", chip.name);
        assert_eq!(size("eeprom"), (0, eeprom), "{}", chip.name);
    }
}

fn register(chip: &Chip, peripheral: &str, name: &str) -> microsim_chipdesc::Register {
    let peripheral = chip.peripheral(peripheral).unwrap();
    peripheral.registers.iter().find(|r| r.name == name).unwrap().clone()
}

/// DS40002061B and DS40002065A section 7.5.1: the stack pointer starts at
/// RAMEND, the last address of SRAM, which figure 8-3 of each gives as 0x08FF
/// for the 328P and 0x04FF for the 168P.
#[test]
fn the_stack_pointer_starts_at_the_end_of_sram() {
    for (chip, ramend) in [("atmega328p", 0x08FF), ("atmega168p", 0x04FF)] {
        let chip = description(chip);
        let sp = register(&chip, "CPU", "SP");
        assert_eq!(sp.reset, Reset { value: ramend, defined: 0xFFFF }, "{}", chip.name);
        let sram = chip.memories.iter().find(|m| m.name == "sram").unwrap();
        assert_eq!(sram.start + sram.size.unwrap() - 1, ramend, "{}", chip.name);
        assert_eq!(sp.byte_names, ["SPL", "SPH"]);
    }
}

/// DS40002061B sections 9.12.2, 11.9.1, 11.9.2 and 23.3.2: what a fuse, the
/// cause of the reset or a pin decides is undefined.
#[test]
fn bits_that_depend_on_fuses_resets_or_pins_are_undefined() {
    let chip = description("atmega328p");
    assert_eq!(register(&chip, "CPU", "CLKPR").reset.defined, 0xF0);
    assert_eq!(register(&chip, "CPU", "MCUSR").reset.defined, 0xF0);
    assert_eq!(register(&chip, "CPU", "OSCCAL").reset.defined, 0x00);
    assert_eq!(register(&chip, "WDT", "WDTCSR").reset, Reset { value: 0, defined: 0xF7 });
    assert_eq!(register(&chip, "AC", "ACSR").reset, Reset { value: 0, defined: 0xDF });
}

/// DS40002061B sections 14.4.4, 14.4.7 and 14.4.10: PINx follows the pins,
/// and PINC's bit 7, which has no pin, reads as 0.
#[test]
fn pin_registers_follow_the_pins_but_for_pinc_bit_7() {
    let chip = description("atmega328p");
    assert_eq!(register(&chip, "PORTB", "PINB").reset.defined, 0x00);
    assert_eq!(register(&chip, "PORTC", "PINC").reset, Reset { value: 0, defined: 0x80 });
    assert_eq!(register(&chip, "PORTD", "PIND").reset.defined, 0x00);
}

/// DS40002061B section 8.6.1: the 328P's EEAR is undefined after reset, and
/// bits 15 to 10 read as zero. DS40002065A section 8.6.1: the 168P's is too,
/// and bits 15 to 9 read as zero, as its EEPROM has 512 bytes.
#[test]
fn the_eeprom_address_is_undefined_after_reset() {
    let chip = description("atmega328p");
    let eear = register(&chip, "EEPROM", "EEAR");
    assert_eq!(eear.reset, Reset { value: 0, defined: 0xFC00 });
    assert_eq!(eear.byte_names, ["EEARL", "EEARH"]);
    let chip = description("atmega168p");
    let eear = register(&chip, "EEPROM", "EEAR");
    assert_eq!(eear.reset, Reset { value: 0, defined: 0xFE00 });
}

/// DS40002065A section 11.9.1 places MCUSR at 0x55, MCUCR's address. Its
/// register summary, chapter 31, places it at 0x54, as DS40002061B does.
#[test]
fn the_168ps_mcusr_is_where_the_register_summary_places_it() {
    let chip = description("atmega168p");
    assert_eq!(register(&chip, "CPU", "MCUSR").address, 0x54);
    assert_eq!(register(&chip, "CPU", "MCUCR").address, 0x55);
}

/// DS40002061B sections 20.11.2, 20.11.4, 22.9.3 to 22.9.5: the registers
/// whose reset value is not 0.
#[test]
fn registers_that_reset_to_other_than_zero() {
    let chip = description("atmega328p");
    assert_eq!(register(&chip, "USART0", "UCSR0A").reset.value, 0x20);
    assert_eq!(register(&chip, "USART0", "UCSR0C").reset.value, 0x06);
    assert_eq!(register(&chip, "TWI", "TWSR").reset.value, 0xF8);
    assert_eq!(register(&chip, "TWI", "TWDR").reset.value, 0xFF);
    assert_eq!(register(&chip, "TWI", "TWAR").reset.value, 0xFE);
}

/// DS40002061B section 10.11.3: each bit of PRR stops a peripheral's clock
/// when set, and PRR is 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    let chip = description("atmega328p");
    let atdf = atdf("ATmega328P");
    let prr = atdf.module("CPU").unwrap().register_groups[0]
        .registers
        .iter()
        .find(|r| r.name == "PRR")
        .unwrap();
    let expected = [
        ("TWI", 7, "PRTWI"),
        ("TC2", 6, "PRTIM2"),
        ("TC0", 5, "PRTIM0"),
        ("TC1", 3, "PRTIM1"),
        ("SPI", 2, "PRSPI"),
        ("USART0", 1, "PRUSART0"),
        ("ADC", 0, "PRADC"),
    ];
    for (peripheral, bit, name) in expected {
        let gate = chip.peripheral(peripheral).unwrap().gate.clone().unwrap();
        assert_eq!((&gate.peripheral[..], &gate.register[..]), ("CPU", "PRR"), "{peripheral}");
        assert_eq!(gate.bit, bit, "{peripheral}");
        assert!(!gate.on_when_set && gate.on_at_reset, "{peripheral}");
        let field = prr.bitfields.iter().find(|f| f.mask == 1 << bit).unwrap();
        assert_eq!(field.name, name);
    }
    let gated = chip.peripherals.iter().filter(|p| p.gate.is_some()).count();
    assert_eq!(gated, expected.len());
}

/// DS40002061B table 12-6: the vectors and their numbers, from 1 for RESET.
/// The family file takes 1 away, so they are the vectors' indices.
#[test]
fn interrupts_are_the_vectors_of_table_12_6() {
    let chip = description("atmega328p");
    let number = |peripheral: &str, name: &str| {
        let peripheral = chip.peripheral(peripheral).unwrap();
        peripheral.interrupts.iter().find(|i| i.name == name).unwrap().number + 1
    };
    assert_eq!(number("EXINT", "INT0"), 2);
    assert_eq!(number("WDT", "WDT"), 7);
    assert_eq!(number("TC2", "COMPA"), 8);
    assert_eq!(number("TC1", "CAPT"), 11);
    assert_eq!(number("TC0", "OVF"), 17);
    assert_eq!(number("USART0", "RX"), 19);
    assert_eq!(number("EEPROM", "EE_READY"), 23);
    assert_eq!(number("CPU", "SPM_Ready"), 26);
}
