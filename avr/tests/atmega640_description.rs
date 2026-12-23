//! The ATmega2560's description against Microchip's ATDF of it, the witness.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of DS40002211A, the datasheet, that decides which.

mod witness;

use microsim_core::units::Voltage;
use microsim_desc::{Chip, Reset};
use witness::{
    atdf, atdf_boot_words, atdf_signature, avr_core, differences, fuse_differences,
    lock_differences, speed_grade, supply_pins,
};

fn atmega2560() -> Chip {
    microsim_avr::atmega640::atmega2560().unwrap_or_else(|error| panic!("{error}"))
}

#[test]
fn the_2560_differs_from_its_atdf_only_where_the_datasheet_says_so() {
    // Tables 13-3, 13-9 and 13-21: port A, port C and PG2 to PG0 carry the
    // external memory interface's address, data and strobes. The ATDF has
    // no module for the interface, and gives the pins no signals.
    let mut xmem: Vec<String> = Vec::new();
    xmem.extend((0..8).map(|i| format!("PA{i}: XMEM.AD{i}, not in the ATDF")));
    xmem.extend((0..8).map(|i| format!("PC{i}: XMEM.A{}, not in the ATDF", i + 8)));
    let mut expected: Vec<String> = vec![
        // Table 14-1: RESET is vector 1, of no peripheral.
        "RESET: no peripheral's".into(),
    ];
    expected.extend(xmem);
    expected.extend(
        [
            // Table 13-15: the divided system clock output is CLKO, with the
            // letter O. The ATDF gives it as signal CLKO with index 0.
            "PE7: CPU.CLKO, not in the ATDF",
            "PG0: XMEM.WR, not in the ATDF",
            "PG1: XMEM.RD, not in the ATDF",
            "PG2: XMEM.ALE, not in the ATDF",
            // Table 13-24: PH7 is T4. The ATDF gives T4 to a pad "PBH7",
            // which no package has.
            "PH7: TC4.T, not in the ATDF",
            // Sections 2.3.14 to 2.3.16: RESET is the chip's and XTAL1 and
            // XTAL2 the oscillator's, on pins of their own. The ATDF has the
            // pins, but lists no signals on them.
            "RESET: RESET, not in the ATDF",
            "XTAL1: CPU.XTAL1, not in the ATDF",
            "XTAL2: CPU.XTAL2, not in the ATDF",
            "PBH7: the ATDF's TC4.T, not ours",
            "PE7: the ATDF's CPU.CLKO0, not ours",
            // Section 35.4: the -CU parts come in the 100C1 ball grid array,
            // whose balls are named by row and column. The description
            // numbers pins, and leaves the package out.
            "ATDF has part ATmega2560V-8CU",
            "ATDF has part ATmega2560-16CU",
            "ATDF has package CBGA100",
        ]
        .map(String::from),
    );
    assert_eq!(differences(&atmega2560(), &atdf("ATmega2560")), expected);
}

/// Table 30-5 gives SUT1..0 and CKSEL3..0 as two fuses. The ATDF has one
/// field of six bits. Otherwise the ATDF gives the default values of tables
/// 30-1 and 30-3 to 30-5.
#[test]
fn the_fuses_and_lock_bits_differ_from_the_atdf_only_where_the_datasheet_says_so() {
    let atdf = atdf("ATmega2560");
    let expected = [
        "fuse LOW: CKSEL, not in the ATDF",
        "fuse LOW: SUT, not in the ATDF",
        "fuse LOW: the ATDF's SUT_CKSEL, not ours",
    ];
    assert_eq!(fuse_differences(&atmega2560(), &atdf), expected);
    assert_eq!(lock_differences(&atmega2560(), &atdf), [""; 0]);
}

/// The bytes of fuses or lock bits, by name, as the chip is shipped.
fn shipped(bytes: &[microsim_desc::Fuse]) -> Vec<(&str, u32)> {
    bytes.iter().map(|byte| (&byte.name[..], byte.shipped)).collect()
}

/// Tables 30-5, 30-4 and 30-3: the fuse bytes' default values, low, high
/// and extended. Table 30-1: the lock bits'.
#[test]
fn the_chip_is_shipped_as_tables_30_1_to_30_5_give() {
    let chip = atmega2560();
    assert_eq!(shipped(&chip.fuses), [("LOW", 0x62), ("HIGH", 0x99), ("EXTENDED", 0xFF)]);
    assert_eq!(shipped(&chip.locks), [("LOCKBIT", 0xFF)]);
}

/// The value of a fuse, such as `"CKSEL"`, as `chip` is shipped.
fn fuse(chip: &Chip, name: &str) -> u32 {
    for fuse in &chip.fuses {
        if let Some(field) = fuse.fields.iter().find(|field| field.name == name) {
            return (fuse.shipped & field.mask()) >> field.bit;
        }
    }
    panic!("{} has no fuse {name}", chip.name);
}

/// Section 10.3.1: the chip is shipped to run from the internal RC
/// oscillator, CKSEL 0010, divided by 8, with the longest start-up time, SUT
/// 10. Table 30-4: with JTAG on, and the largest boot section, which reset
/// does not start.
#[test]
fn the_2560_is_shipped_for_the_rc_oscillator() {
    let chip = atmega2560();
    assert_eq!(fuse(&chip, "CKSEL"), 0b0010);
    assert_eq!(fuse(&chip, "SUT"), 0b10);
    assert_eq!(fuse(&chip, "CKDIV8"), 0);
    assert_eq!(fuse(&chip, "JTAGEN"), 0);
    assert_eq!(fuse(&chip, "OCDEN"), 1);
    assert_eq!(fuse(&chip, "BOOTSZ"), 0b00);
    assert_eq!(fuse(&chip, "BOOTRST"), 1);
}

/// Section 30.3, table 30-6.
#[test]
fn the_signature_is_that_of_table_30_6() {
    let chip = atmega2560();
    assert_eq!(avr_core(&chip).signature, [0x1E, 0x98, 0x01]);
    assert_eq!(avr_core(&chip).signature, atdf_signature(&atdf("ATmega2560")));
}

/// Table 29-13, by BOOTSZ from 00.
#[test]
fn the_boot_sizes_are_those_of_table_29_13() {
    let chip = atmega2560();
    assert_eq!(avr_core(&chip).boot_words, [4096, 2048, 1024, 512]);
    assert_eq!(avr_core(&chip).boot_words, atdf_boot_words(&chip, &atdf("ATmega2560")));
}

/// Table 30-7: the flash has 1024 pages of 128 words. The ATDF gives the
/// page in bytes.
#[test]
fn a_flash_page_has_128_words_as_in_table_30_7() {
    assert_eq!(avr_core(&atmega2560()).page_words, Some(128));
    let atdf = atdf("ATmega2560");
    let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
    assert_eq!(flash.page_size, Some(256));
}

/// Table 29-14: the No Read-While-Write section is the last 32 pages, from
/// word 0x1F000 to 0x1FFFF. The ATDF does not give it.
#[test]
fn the_no_read_while_write_section_is_that_of_table_29_14() {
    assert_eq!(avr_core(&atmega2560()).nrww_words, Some(0x1_FFFF - 0x1_F000 + 1));
}

/// Sections 8.1 to 8.3 and figure 8-2: 256K bytes of flash, 8K bytes of SRAM
/// after the registers and the extended I/O, and 4K bytes of EEPROM.
#[test]
fn the_memories_are_those_of_sections_8_1_to_8_3() {
    let chip = atmega2560();
    let size = |name: &str| {
        let memory = chip.memories.iter().find(|m| m.name == name).unwrap();
        (memory.start, memory.size.unwrap())
    };
    assert_eq!(size("flash"), (0, 0x4_0000));
    assert_eq!(size("sram"), (0x0200, 0x2000));
    assert_eq!(size("eeprom"), (0, 0x1000));
}

fn register(chip: &Chip, peripheral: &str, name: &str) -> microsim_desc::Register {
    let peripheral = chip.peripheral(peripheral).unwrap();
    peripheral.registers.iter().find(|r| r.name == name).unwrap().clone()
}

/// Section 7.6: the stack pointer starts at the last address of SRAM,
/// 0x21FF.
#[test]
fn the_stack_pointer_starts_at_the_end_of_sram() {
    let sp = register(&atmega2560(), "CPU", "SP");
    assert_eq!(sp.reset, Reset { value: 0x21FF, defined: 0xFFFF });
    assert_eq!(sp.byte_names, ["SPL", "SPH"]);
}

/// Sections 7.6.1 and 7.6.2: RAMPZ and EIND extend Z for ELPM, and for
/// EICALL and EIJMP, and reset to 0. Chapter 33 has them at 0x5B and 0x5C.
#[test]
fn rampz_and_eind_are_the_cores() {
    let chip = atmega2560();
    for (name, address) in [("RAMPZ", 0x5B), ("EIND", 0x5C)] {
        let register = register(&chip, "CPU", name);
        assert_eq!(register.address, address, "{name}");
        assert_eq!(register.reset, Reset { value: 0, defined: 0xFF }, "{name}");
    }
}

/// Sections 9.4.1 and 9.4.2: XMCRA and XMCRB are the external memory
/// interface's, and reset to 0. The ATDF groups them with the CPU's.
#[test]
fn the_external_memory_interface_has_xmcra_and_xmcrb() {
    let chip = atmega2560();
    for (name, address) in [("XMCRA", 0x74), ("XMCRB", 0x75)] {
        let register = register(&chip, "XMEM", name);
        assert_eq!(register.address, address, "{name}");
        assert_eq!(register.reset, Reset { value: 0, defined: 0xFF }, "{name}");
    }
}

/// Section 35.4: the parts in the 100-lead TQFP.
#[test]
fn parts_come_in_the_package_of_the_ordering_information() {
    let chip = atmega2560();
    let parts: Vec<_> = chip.parts.iter().map(|p| (&p.name[..], &p.package[..])).collect();
    assert_eq!(parts, [("ATmega2560-16AU", "100A"), ("ATmega2560V-8AU", "100A")]);
}

/// Figure 1-1: the package's pins carry every pad.
#[test]
fn the_package_carries_every_pad() {
    let chip = atmega2560();
    let mut every: Vec<_> = chip.pads.iter().map(|pad| pad.name.clone()).collect();
    every.sort();
    let [package] = &chip.packages[..] else { panic!("one package") };
    let mut pads: Vec<_> = package.pins.iter().flat_map(|(_, pads)| pads.iter().cloned()).collect();
    pads.sort();
    assert_eq!(pads, every);
}

/// Figure 1-1: where some pads are, from pin 1.
#[test]
fn pins_carry_the_pads_figure_1_1_gives_them() {
    let chip = atmega2560();
    let package = chip.packages.iter().find(|p| p.name == "100A").unwrap();
    let pin = |number: u32| package.pin(&number.to_string()).map(|pads| &pads[0][..]);
    assert_eq!(pin(1), Some("PG5"));
    assert_eq!(pin(10), None, "VCC");
    assert_eq!(pin(27), Some("PH7"));
    assert_eq!(pin(30), Some("RESET"));
    assert_eq!(pin(33), Some("XTAL2"));
    assert_eq!(pin(34), Some("XTAL1"));
    assert_eq!(pin(71), Some("PA7"));
    assert_eq!(pin(78), Some("PA0"));
    assert_eq!(pin(79), Some("PJ7"));
    assert_eq!(pin(97), Some("PF0"));
    assert_eq!(pin(98), None, "AREF");
    assert_eq!(pin(100), None, "AVCC");
}

/// DS40002211A figure 1-1: the supply pins of the 100-lead TQFP, four of VCC
/// and five of GND. No pin is left unconnected.
#[test]
fn supply_pins_are_those_of_figure_1_1() {
    let chip = atmega2560();
    let pins = [
        "10 VCC", "11 GND", "31 VCC", "32 GND", "61 VCC", "62 GND", "80 VCC", "81 GND", "98 AREF",
        "99 GND", "100 AVCC",
    ];
    assert_eq!(supply_pins(&chip, "100A"), (pins.map(String::from).to_vec(), 100));
    assert!(chip.supplies.iter().all(|supply| supply.checked));
}

/// DS40002211A section 35.4: the ATmega2560 needs more than the ATmega2560V.
#[test]
fn vcc_is_in_the_range_of_the_ordering_information() {
    let chip = atmega2560();
    let range = |part: &str| {
        let supplies = chip.supplies_of(chip.part(part).unwrap());
        let vcc = supplies.iter().find(|supply| supply.name == "VCC").unwrap();
        vcc.range.map(|range| (range.minimum, range.maximum)).unwrap()
    };
    let volts = |mv| Some(Voltage::from_mv(mv));
    assert_eq!(range("ATmega2560V-8AU"), (volts(1800), volts(5500)));
    assert_eq!(range("ATmega2560-16AU"), (volts(4500), volts(5500)));
}

/// DS40002211A figure 31-1 for the ATmega2560V and 31-4 for the ATmega2560.
#[test]
fn the_speed_grades_are_those_of_section_31_2() {
    let chip = atmega2560();
    assert_eq!(speed_grade(&chip, "ATmega2560V-8AU"), [(1800, 4), (2700, 8)]);
    assert_eq!(speed_grade(&chip, "ATmega2560-16AU"), [(4500, 16)]);
}

/// Section 2.3: every port has eight pins, but port G, which has six.
#[test]
fn the_ports_have_the_pins_of_section_2_3() {
    let chip = atmega2560();
    for port in "ABCDEFGHJKL".chars() {
        let pads = chip.pads.iter().filter_map(|pad| pad.port.as_ref());
        let pinned = pads
            .filter(|bit| bit.peripheral == format!("PORT{port}"))
            .fold(0, |bits, b| bits | 1 << b.bit);
        assert_eq!(pinned, if port == 'G' { 0x3F } else { 0xFF }, "PORT{port}");
    }
}

/// Sections 2.3.14 to 2.3.16: RESET, XTAL1 and XTAL2 are pins of their own,
/// of no port.
#[test]
fn reset_and_the_oscillator_have_pins_of_no_port() {
    let chip = atmega2560();
    for name in ["RESET", "XTAL1", "XTAL2"] {
        assert_eq!(chip.pad(name).unwrap().port, None, "{name}");
    }
}

/// Table 14-1: the vectors and their numbers, from 1 for RESET. The family
/// file takes 1 away, so they are the vectors' indices.
#[test]
fn interrupts_are_the_vectors_of_table_14_1() {
    let chip = atmega2560();
    let number = |peripheral: &str, name: &str| {
        let peripheral = chip.peripheral(peripheral).unwrap();
        peripheral.interrupts.iter().find(|i| i.name == name).unwrap().number + 1
    };
    assert_eq!(number("EXINT", "INT0"), 2);
    assert_eq!(number("EXINT", "INT7"), 9);
    assert_eq!(number("EXINT", "PCINT2"), 12);
    assert_eq!(number("WDT", "WDT"), 13);
    assert_eq!(number("TC2", "COMPA"), 14);
    assert_eq!(number("TC1", "CAPT"), 17);
    assert_eq!(number("TC0", "OVF"), 24);
    assert_eq!(number("SPI", "STC"), 25);
    assert_eq!(number("USART0", "RX"), 26);
    assert_eq!(number("AC", "ANALOG_COMP"), 29);
    assert_eq!(number("EEPROM", "EE_READY"), 31);
    assert_eq!(number("TC3", "OVF"), 36);
    assert_eq!(number("USART1", "TX"), 39);
    assert_eq!(number("TWI", "TWI"), 40);
    assert_eq!(number("CPU", "SPM_READY"), 41);
    assert_eq!(number("TC4", "CAPT"), 42);
    assert_eq!(number("TC5", "OVF"), 51);
    assert_eq!(number("USART2", "RX"), 52);
    assert_eq!(number("USART3", "TX"), 57);
}

/// Sections 11.10.2 and 11.10.3: each bit of PRR0 and PRR1 stops a
/// peripheral's clock when set, and both are 0 after reset. The ATDF names
/// the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    let chip = atmega2560();
    let atdf = atdf("ATmega2560");
    let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
    let expected = [
        ("TWI", "PRR0", 7, "PRTWI"),
        ("TC2", "PRR0", 6, "PRTIM2"),
        ("TC0", "PRR0", 5, "PRTIM0"),
        ("TC1", "PRR0", 3, "PRTIM1"),
        ("SPI", "PRR0", 2, "PRSPI"),
        ("USART0", "PRR0", 1, "PRUSART0"),
        ("ADC", "PRR0", 0, "PRADC"),
        ("TC5", "PRR1", 5, "PRTIM5"),
        ("TC4", "PRR1", 4, "PRTIM4"),
        ("TC3", "PRR1", 3, "PRTIM3"),
        ("USART3", "PRR1", 2, "PRUSART3"),
        ("USART2", "PRR1", 1, "PRUSART2"),
        ("USART1", "PRR1", 0, "PRUSART1"),
    ];
    for (peripheral, register, bit, name) in expected {
        let gate = chip.peripheral(peripheral).unwrap().gate.clone().unwrap();
        assert_eq!((&gate.peripheral[..], &gate.register[..]), ("CPU", register), "{peripheral}");
        assert_eq!(gate.bit, bit, "{peripheral}");
        assert!(!gate.on_when_set && gate.on_at_reset, "{peripheral}");
        let theirs = registers.iter().find(|r| r.name == register).unwrap();
        let field = theirs.bitfields.iter().find(|f| f.mask == 1 << bit).unwrap();
        assert_eq!(field.name, name);
    }
    let gated = chip.peripherals.iter().filter(|p| p.gate.is_some()).count();
    assert_eq!(gated, expected.len());
}

/// Sections 10.13.1, 10.13.2 and 12.5.1: what a fuse or the cause of the
/// reset decides is undefined. Section 13.4.22: PING's bits 7 and 6, which
/// have no pins, are 0.
#[test]
fn bits_that_depend_on_fuses_resets_or_pins_are_undefined() {
    let chip = atmega2560();
    assert_eq!(register(&chip, "CPU", "CLKPR").reset.defined, 0xF0);
    assert_eq!(register(&chip, "CPU", "MCUSR").reset, Reset { value: 0, defined: 0xE0 });
    assert_eq!(register(&chip, "CPU", "OSCCAL").reset.defined, 0x00);
    assert_eq!(register(&chip, "PORTG", "PING").reset, Reset { value: 0, defined: 0xC0 });
    assert_eq!(register(&chip, "PORTA", "PINA").reset.defined, 0x00);
}

/// Section 9.2.1.1: EEAR11 to EEAR0 are undefined after reset, and bits 15
/// to 12 read as zero.
#[test]
fn the_eeprom_address_is_undefined_after_reset() {
    let eear = register(&atmega2560(), "EEPROM", "EEAR");
    assert_eq!(eear.reset, Reset { value: 0, defined: 0xF000 });
    assert_eq!(eear.byte_names, ["EEARL", "EEARH"]);
}

/// Sections 22.10.2, 22.10.4 and 24.9.3 to 24.9.5: the registers whose reset
/// value is not 0.
#[test]
fn registers_that_reset_to_other_than_zero() {
    let chip = atmega2560();
    for n in 0..4 {
        let usart = format!("USART{n}");
        assert_eq!(register(&chip, &usart, &format!("UCSR{n}A")).reset.value, 0x20);
        assert_eq!(register(&chip, &usart, &format!("UCSR{n}C")).reset.value, 0x06);
    }
    assert_eq!(register(&chip, "TWI", "TWSR").reset.value, 0xF8);
    assert_eq!(register(&chip, "TWI", "TWDR").reset.value, 0xFF);
    assert_eq!(register(&chip, "TWI", "TWAR").reset.value, 0xFE);
}

/// Section 18.4.1: GTCCR halts the prescaler that Timer/Counter0, 1, 3, 4
/// and 5 share, and Timer/Counter2's.
#[test]
fn gtccr_is_shared_by_every_timer() {
    let chip = atmega2560();
    let gtccr = chip.shared.iter().find(|s| s.register.name == "GTCCR").unwrap();
    assert_eq!((gtccr.register.address, gtccr.register.bits), (0x43, Some(0b1000_0011)));
    let mut by = gtccr.by.clone();
    by.sort();
    assert_eq!(by, ["TC0", "TC1", "TC2", "TC3", "TC4", "TC5"]);
}

/// Everything is checked against the datasheet.
#[test]
fn everything_is_checked() {
    assert_eq!(atmega2560().unchecked(), [""; 0]);
}
