//! The ATmega16U2's description against Microchip's ATDF of it, the witness.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of Atmel-7799E, the datasheet, that decides which.

mod witness;

use microsim_core::units::Voltage;
use microsim_desc::{Chip, Reset};
use witness::{
    atdf, atdf_boot_words, atdf_signature, avr_core, differences, fuse_differences,
    lock_differences, speed_grade, supply_pins,
};

fn atmega16u2() -> Chip {
    microsim_avr::atmega8u2::atmega16u2().unwrap_or_else(|error| panic!("{error}"))
}

#[test]
fn the_16u2_differs_from_its_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        // The register summary, chapter 28, has nothing at 0x5C.
        "ATDF has CPU.EIND at 0x5C",
        // Table 11-1: RESET is vector 1, of no peripheral.
        "RESET: no peripheral's",
        // Sections 2.2.7 and 2.2.8: D- and D+ are the USB controller's, on
        // pins of their own. The ATDF has the pins, but lists no signals on
        // them.
        "DM: USB_DEVICE.DM, not in the ATDF",
        "DP: USB_DEVICE.DP, not in the ATDF",
        // Table 12-3 and the ATDF name PB1 SCLK. Chapter 17 and table 12-5
        // name it SCK, as the description does for every chip.
        "PB1: SPI.SCK, not in the ATDF",
        // Table 12-3: PB2 is PDI and PB3 PDO in serial programming.
        "PB2: SPI.PDI, not in the ATDF",
        "PB3: SPI.PDO, not in the ATDF",
        // Section 2.2.14 and table 12-6: PC0 is XTAL2, the oscillator's
        // output. Section 2.2.12: PC1 is RESET, which the description gives
        // as the chip's signal. Table 12-6: PC7 is CLKO, the divided system
        // clock output.
        "PC0: CPU.XTAL2, not in the ATDF",
        "PC1: RESET, not in the ATDF",
        "PC7: CPU.CLKO, not in the ATDF",
        // Section 23.6.3: HWB, on PD7, is sampled by the reset logic, which
        // the description gives as the chip's, as RESET.
        "PD7: HWB, not in the ATDF",
        // Section 2.2.13: XTAL1 is the oscillator's input, on a pin of its
        // own.
        "XTAL1: CPU.XTAL1, not in the ATDF",
        // PB1, as above.
        "PB1: the ATDF's SPI.SCLK, not ours",
        // Figure 1-1 and sections 2.2.7 and 2.2.8 name pins 30 and 29 D-
        // and D+, as the ATDF does. The description names them DM and DP,
        // as the ATmega32U4's does, whose ATDF has those names.
        "package 32A: pins differ from the ATDF's",
        "package 32M1-A: pins differ from the ATDF's",
    ];
    assert_eq!(differences(&atmega16u2(), &atdf("ATmega16U2")), expected);
}

/// Table 25-5 gives SUT1..0 and CKSEL3..0 as two fuses. The ATDF has one
/// field of six bits. Table 25-1 has the chip shipped with BLB11, LB2 and
/// LB1 programmed, where the ATDF has no lock bit programmed. The ATDF
/// captions RSTDISBL "Enable PC6 as i/o pin", where section 2.2.12 has RESET
/// on PC1: the comparison does not see captions.
#[test]
fn the_fuses_and_lock_bits_differ_from_the_atdf_only_where_the_datasheet_says_so() {
    let atdf = atdf("ATmega16U2");
    let expected = [
        "fuse LOW: CKSEL, not in the ATDF",
        "fuse LOW: SUT, not in the ATDF",
        "fuse LOW: the ATDF's SUT_CKSEL, not ours",
    ];
    assert_eq!(fuse_differences(&atmega16u2(), &atdf), expected);
    let expected = ["lock LOCKBIT: shipped 0xEC, ATDF Some(255)"];
    assert_eq!(lock_differences(&atmega16u2(), &atdf), expected);
}

/// The bytes of fuses or lock bits, by name, as the chip is shipped.
fn shipped(bytes: &[microsim_desc::Fuse]) -> Vec<(&str, u32)> {
    bytes.iter().map(|byte| (&byte.name[..], byte.shipped)).collect()
}

/// Tables 25-3 to 25-5: the fuse bytes' default values, low, high and
/// extended. Table 25-1: the lock bits'.
#[test]
fn the_parts_are_shipped_as_tables_25_1_to_25_5_give() {
    let chip = atmega16u2();
    assert_eq!(shipped(&chip.fuses), [("LOW", 0x5E), ("HIGH", 0xD9), ("EXTENDED", 0xF4)]);
    assert_eq!(shipped(&chip.locks), [("LOCKBIT", 0xEC)]);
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

/// Table 25-5 and its note 2: the chip is shipped for an 8 MHz crystal,
/// CKSEL 1110, with CKDIV8 programmed. Section 8.3.1 has it shipped to run
/// from the internal RC oscillator, CKSEL 0010 and SUT 10: the fuse table
/// and the ATDF agree, and are followed. Tables 25-3 and 25-4: HWBE and
/// the largest boot section are programmed.
#[test]
fn the_16u2_is_shipped_for_a_crystal() {
    let chip = atmega16u2();
    assert_eq!(fuse(&chip, "CKSEL"), 0b1110);
    assert_eq!(fuse(&chip, "SUT"), 0b01);
    assert_eq!(fuse(&chip, "CKDIV8"), 0);
    assert_eq!(fuse(&chip, "HWBE"), 0);
    assert_eq!(fuse(&chip, "BOOTSZ"), 0b00);
    assert_eq!(fuse(&chip, "BOOTRST"), 1);
    assert_eq!(fuse(&chip, "RSTDISBL"), 1);
}

/// Section 25.3, table 25-6.
#[test]
fn the_signature_is_that_of_table_25_6() {
    let chip = atmega16u2();
    assert_eq!(avr_core(&chip).signature, [0x1E, 0x94, 0x89]);
    assert_eq!(avr_core(&chip).signature, atdf_signature(&atdf("ATmega16U2")));
}

/// Table 23-8, by BOOTSZ from 00.
#[test]
fn the_boot_sizes_are_those_of_table_23_8() {
    let chip = atmega16u2();
    assert_eq!(avr_core(&chip).boot_words, [2048, 1024, 512, 256]);
    assert_eq!(avr_core(&chip).boot_words, atdf_boot_words(&chip, &atdf("ATmega16U2")));
}

/// Sections 7.1 to 7.3 and figure 7-2: 16K bytes of flash, 512 bytes of SRAM
/// after the registers, and 512 bytes of EEPROM.
#[test]
fn the_memories_are_those_of_sections_7_1_to_7_3() {
    let chip = atmega16u2();
    let size = |name: &str| {
        let memory = chip.memories.iter().find(|m| m.name == name).unwrap();
        (memory.start, memory.size.unwrap())
    };
    assert_eq!(size("flash"), (0, 0x4000));
    assert_eq!(size("sram"), (0x0100, 0x0200));
    assert_eq!(size("eeprom"), (0, 0x0200));
}

fn register(chip: &Chip, peripheral: &str, name: &str) -> microsim_desc::Register {
    let peripheral = chip.peripheral(peripheral).unwrap();
    peripheral.registers.iter().find(|r| r.name == name).unwrap().clone()
}

/// Section 6.6: the stack pointer starts at the last address of SRAM,
/// 0x02FF in figure 7-2.
#[test]
fn the_stack_pointer_starts_at_the_end_of_sram() {
    let chip = atmega16u2();
    let sp = register(&chip, "CPU", "SP");
    assert_eq!(sp.reset, Reset { value: 0x02FF, defined: 0xFFFF });
    assert_eq!(sp.byte_names, ["SPL", "SPH"]);
}

/// Section 30.2: the parts and their packages.
#[test]
fn parts_come_in_the_packages_of_the_ordering_information() {
    let chip = atmega16u2();
    let parts: Vec<_> = chip.parts.iter().map(|p| (&p.name[..], &p.package[..])).collect();
    assert_eq!(parts, [("ATmega16U2-AU", "32A"), ("ATmega16U2-MU", "32M1-A")]);
}

/// Figure 1-1: both packages have the same pins, which carry every pad.
#[test]
fn both_packages_carry_every_pad() {
    let chip = atmega16u2();
    let mut every: Vec<_> = chip.pads.iter().map(|pad| pad.name.clone()).collect();
    every.sort();
    for package in &chip.packages {
        let mut pads: Vec<_> =
            package.pins.iter().flat_map(|(_, pads)| pads.iter().cloned()).collect();
        pads.sort();
        assert_eq!(pads, every, "{}", package.name);
    }
}

/// Figure 1-1: where some pads are, from pin 1.
#[test]
fn pins_carry_the_pads_figure_1_1_gives_them() {
    let chip = atmega16u2();
    let package = chip.packages.iter().find(|p| p.name == "32A").unwrap();
    let pin = |number: u32| package.pin(&number.to_string()).map(|pads| &pads[0][..]);
    assert_eq!(pin(1), Some("XTAL1"));
    assert_eq!(pin(2), Some("PC0"));
    assert_eq!(pin(4), None, "VCC");
    assert_eq!(pin(13), Some("PD7"));
    assert_eq!(pin(24), Some("PC1"));
    assert_eq!(pin(27), None, "UCAP");
    assert_eq!(pin(29), Some("DP"));
    assert_eq!(pin(30), Some("DM"));
    assert_eq!(pin(32), None, "AVCC");
}

/// Atmel-7799E figure 1-1: the supply pins, the same in both packages. The
/// chip has no AREF. No pin is left unconnected, and the centre pad of the
/// QFN has no number.
#[test]
fn supply_pins_are_those_of_figure_1_1() {
    let chip = atmega16u2();
    let pins = ["3 GND", "4 VCC", "27 UCAP", "28 UGND", "31 UVCC", "32 AVCC"];
    for package in ["32A", "32M1-A"] {
        assert_eq!(supply_pins(&chip, package), (pins.map(String::from).to_vec(), 32));
    }
    assert!(chip.supplies.iter().all(|supply| supply.checked));
}

/// Atmel-7799E section 30.2.
#[test]
fn vcc_is_in_the_range_of_the_ordering_information() {
    let chip = atmega16u2();
    let range = |part: &str| {
        let supplies = chip.supplies_of(chip.part(part).unwrap());
        let vcc = supplies.iter().find(|supply| supply.name == "VCC").unwrap();
        vcc.range.map(|range| (range.minimum, range.maximum)).unwrap()
    };
    let volts = |mv| Some(Voltage::from_mv(mv));
    assert_eq!(range("ATmega16U2-AU"), (volts(2700), volts(5500)));
}

/// Atmel-7799E section 26.3, figure 26-1.
#[test]
fn the_speed_grades_are_those_of_section_26_3() {
    assert_eq!(speed_grade(&atmega16u2(), "ATmega16U2-AU"), [(2700, 8), (4500, 16)]);
}

/// Section 2.2: the port pins that the packages have: all of port B and D,
/// and port C but PC3.
#[test]
fn the_ports_have_the_pins_of_section_2_2() {
    let chip = atmega16u2();
    for (port, bits) in [("PORTB", 0xFF), ("PORTC", 0xF7), ("PORTD", 0xFF)] {
        let pads = chip.pads.iter().filter_map(|pad| pad.port.as_ref());
        let pinned = pads.filter(|bit| bit.peripheral == port).fold(0, |bits, b| bits | 1 << b.bit);
        assert_eq!(pinned, bits, "{port}");
    }
}

/// Sections 2.2.7, 2.2.8 and 2.2.13: XTAL1, D- and D+ are pins of their own,
/// of no port.
#[test]
fn the_oscillator_input_and_usb_have_pins_of_no_port() {
    let chip = atmega16u2();
    for name in ["XTAL1", "DM", "DP"] {
        assert_eq!(chip.pad(name).unwrap().port, None, "{name}");
    }
}

/// Table 11-1: the vectors and their numbers, from 1 for RESET. The family
/// file takes 1 away, so they are the vectors' indices.
#[test]
fn interrupts_are_the_vectors_of_table_11_1() {
    let chip = atmega16u2();
    let number = |peripheral: &str, name: &str| {
        let peripheral = chip.peripheral(peripheral).unwrap();
        peripheral.interrupts.iter().find(|i| i.name == name).unwrap().number + 1
    };
    assert_eq!(number("EXINT", "INT0"), 2);
    assert_eq!(number("EXINT", "INT7"), 9);
    assert_eq!(number("EXINT", "PCINT1"), 11);
    assert_eq!(number("USB_DEVICE", "GEN"), 12);
    assert_eq!(number("USB_DEVICE", "COM"), 13);
    assert_eq!(number("WDT", "WDT"), 14);
    assert_eq!(number("TC1", "CAPT"), 15);
    assert_eq!(number("TC0", "OVF"), 22);
    assert_eq!(number("SPI", "STC"), 23);
    assert_eq!(number("USART1", "RX"), 24);
    assert_eq!(number("AC", "ANALOG_COMP"), 27);
    assert_eq!(number("EEPROM", "EE_READY"), 28);
    assert_eq!(number("CPU", "SPM_READY"), 29);
}

/// Sections 9.10.2 and 9.10.3: each bit of PRR0 and PRR1 stops a peripheral's
/// clock when set, and both are 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    let chip = atmega16u2();
    let atdf = atdf("ATmega16U2");
    let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
    let expected = [
        ("TC0", "PRR0", 5, "PRTIM0"),
        ("TC1", "PRR0", 3, "PRTIM1"),
        ("SPI", "PRR0", 2, "PRSPI"),
        ("USB_DEVICE", "PRR1", 7, "PRUSB"),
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

/// Sections 8.11.1 to 8.11.5 and 10.5.1: what a fuse, the cause of the reset
/// or the clocks decide is undefined.
#[test]
fn bits_that_depend_on_fuses_resets_or_clocks_are_undefined() {
    let chip = atmega16u2();
    assert_eq!(register(&chip, "CPU", "CLKPR").reset.defined, 0xF0);
    assert_eq!(register(&chip, "CPU", "MCUSR").reset.defined, 0xD0);
    assert_eq!(register(&chip, "CPU", "OSCCAL").reset.defined, 0x00);
    assert_eq!(register(&chip, "CPU", "CLKSEL0").reset, Reset { value: 0, defined: 0x02 });
    assert_eq!(register(&chip, "CPU", "CLKSEL1").reset, Reset { value: 0x20, defined: 0xF0 });
    assert_eq!(register(&chip, "CPU", "CLKSTA").reset, Reset { value: 0, defined: 0xFC });
}

/// Section 7.5.1: EEAR is undefined after reset, and bits 15 to 12 read as
/// zero.
#[test]
fn the_eeprom_address_is_undefined_after_reset() {
    let eear = register(&atmega16u2(), "EEPROM", "EEAR");
    assert_eq!(eear.reset, Reset { value: 0, defined: 0xF000 });
    assert_eq!(eear.byte_names, ["EEARL", "EEARH"]);
}

/// The CPU has no RCCTRL: the register summary, chapter 28, has nothing at
/// 0x67, and section 8.6 gives the RC oscillator 8 MHz only.
#[test]
fn there_is_no_rcctrl() {
    let cpu = atmega16u2().peripheral("CPU").unwrap().clone();
    assert!(cpu.registers.iter().all(|register| register.name != "RCCTRL"));
}

/// Table 25-7: the flash has 128 pages of 64 words. The ATDF gives the page in
/// bytes.
#[test]
fn a_flash_page_has_64_words_as_in_table_25_7() {
    assert_eq!(avr_core(&atmega16u2()).page_words, Some(64));
    let atdf = atdf("ATmega16U2");
    let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
    assert_eq!(flash.page_size, Some(128));
}

/// Table 23-12: the No Read-While-Write section is the last 32 pages, from word
/// 0x1800 to 0x1FFF. The ATDF does not give it.
#[test]
fn the_no_read_while_write_section_is_that_of_table_23_12() {
    assert_eq!(avr_core(&atmega16u2()).nrww_words, Some(0x1FFF - 0x1800 + 1));
}

/// The whole description is checked against the datasheet.
#[test]
fn everything_is_checked() {
    assert_eq!(atmega16u2().unchecked(), [""; 0]);
}
