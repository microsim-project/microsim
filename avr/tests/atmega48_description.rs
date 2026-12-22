//! The ATmega328P's and 168P's descriptions against Microchip's ATDFs of
//! them, the witnesses. Every difference is a mistake in one of the two, and
//! is listed here with the section of the datasheet that decides which:
//! DS40002061B for the 328P and DS40002065A for the 168P.

mod witness;

use microsim_core::units::Voltage;
use microsim_desc::{Chip, Reset};
use witness::{
    atdf, atdf_boot_words, atdf_signature, avr_core, differences, fuse_differences,
    lock_differences, speed_grade, supply_pins,
};

/// A chip's description, as the crate builds it, such as `"atmega328p"`'s.
fn description(chip: &str) -> Chip {
    let chip = match chip {
        "atmega328p" => microsim_avr::atmega48::atmega328p(),
        "atmega168p" => microsim_avr::atmega48::atmega168p(),
        _ => panic!("no description of {chip}"),
    };
    chip.unwrap_or_else(|error| panic!("{error}"))
}

/// Where a description and its ATDF differ, and why the description is
/// right. The 328P and 168P differ from their ATDFs in the same ways, and
/// DS40002065A gives the 168P the same tables as DS40002061B the 328P, but for
/// the vectors, its table 12-4.
const DIFFERENCES: &[&str] = &[
    // Table 12-6: RESET is vector 1, of no peripheral.
    "RESET: no peripheral's",
    // Section 1.1.9: ADC6 and ADC7 are the ADC's inputs on pins of their own.
    // The ATDF has the pins, but lists no signals on them.
    "ADC6: ADC.ADC6, not in the ATDF",
    "ADC7: ADC.ADC7, not in the ATDF",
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
    let mut expected = DIFFERENCES.to_vec();
    // DS40002065A section 33.3: no 168P part comes in the 28-pad package,
    // which figure 1-1 gives the 48P and 88P.
    expected.push("ATDF has package QFN28");
    assert_eq!(differences(&description("atmega168p"), &atdf("ATmega168P")), expected);
}

#[test]
fn the_fuses_differ_from_the_atdfs_only_where_the_datasheets_say_so() {
    // DS40002061B table 28-9 and DS40002065A table 28-7 give SUT1..0 and
    // CKSEL3..0 as two fuses. The ATDFs have one field of six bits.
    let expected = [
        "fuse LOW: CKSEL, not in the ATDF",
        "fuse LOW: SUT, not in the ATDF",
        "fuse LOW: the ATDF's SUT_CKSEL, not ours",
    ];
    assert_eq!(fuse_differences(&description("atmega328p"), &atdf("ATmega328P")), expected);
    assert_eq!(fuse_differences(&description("atmega168p"), &atdf("ATmega168P")), expected);
}

/// The value of a fuse, such as `"CKSEL"`, as the chip is shipped.
fn shipped(chip: &Chip, name: &str) -> u32 {
    for fuse in &chip.fuses {
        if let Some(field) = fuse.fields.iter().find(|field| field.name == name) {
            return (fuse.shipped & field.mask()) >> field.bit;
        }
    }
    panic!("{} has no fuse {name}", chip.name);
}

/// The fuse byte that has a fuse.
fn byte_of<'a>(chip: &'a Chip, name: &str) -> &'a str {
    let fuse = chip.fuses.iter().find(|fuse| fuse.fields.iter().any(|f| f.name == name));
    &fuse.unwrap().name
}

/// DS40002061B section 28.2 and DS40002065A section 28.2: the fuse bytes'
/// default values, low, high and extended.
#[test]
fn the_fuses_are_shipped_as_section_28_2_gives() {
    for (chip, values) in [("atmega328p", [0x62, 0xD9, 0xFF]), ("atmega168p", [0x62, 0xDF, 0xF9])] {
        let chip = description(chip);
        let fuses: Vec<_> = chip.fuses.iter().map(|fuse| (&fuse.name[..], fuse.shipped)).collect();
        let expected = [("LOW", values[0]), ("HIGH", values[1]), ("EXTENDED", values[2])];
        assert_eq!(fuses, expected, "{}", chip.name);
    }
}

/// DS40002061B tables 28-6 and 28-8, and DS40002065A tables 28-5 and 28-6.
#[test]
fn the_boot_fuses_are_in_the_high_byte_of_the_328p_and_the_extended_byte_of_the_168p() {
    let atmega328p = description("atmega328p");
    let atmega168p = description("atmega168p");
    for name in ["BOOTSZ", "BOOTRST"] {
        assert_eq!(byte_of(&atmega328p, name), "HIGH");
        assert_eq!(byte_of(&atmega168p, name), "EXTENDED");
    }
    assert_eq!(byte_of(&atmega328p, "BODLEVEL"), "EXTENDED");
    assert_eq!(byte_of(&atmega168p, "BODLEVEL"), "HIGH");
}

/// DS40002061B and DS40002065A section 9.2.1: shipped, a chip runs from the
/// internal RC oscillator at 8 MHz, divided by 8, with the longest start-up
/// time: CKSEL = 0010, SUT = 10 and CKDIV8 programmed.
#[test]
fn the_shipped_clock_is_the_internal_rc_oscillator_divided_by_8() {
    for chip in ["atmega328p", "atmega168p"] {
        let chip = description(chip);
        assert_eq!(shipped(&chip, "CKSEL"), 0b0010);
        assert_eq!(shipped(&chip, "SUT"), 0b10);
        assert_eq!(shipped(&chip, "CKDIV8"), 0);
    }
}

/// The pads on a package's pins.
fn pads_of(chip: &Chip, package: &str) -> Vec<String> {
    let package = chip.packages.iter().find(|p| p.name == package).unwrap();
    package.pins.iter().flat_map(|(_, pads)| pads.clone()).collect()
}

/// DS40002061B figure 1-1: the 32-pin packages carry every pad, ADC6 and
/// ADC7 among them, and the 28-pin ones all but those two.
#[test]
fn the_32_pin_packages_carry_every_pad() {
    let chip = description("atmega328p");
    let mut every: Vec<_> = chip.pads.iter().map(|pad| pad.name.clone()).collect();
    every.sort();
    for package in ["32A", "32M1-A"] {
        let mut pads = pads_of(&chip, package);
        pads.sort();
        assert_eq!(pads, every, "{package}");
    }
    for package in ["28M1", "28P3"] {
        let pads = pads_of(&chip, package);
        assert_eq!(pads.len(), every.len() - 2, "{package}");
        assert!(!pads.iter().any(|pad| pad.starts_with("ADC")), "{package}");
    }
}

/// DS40002061B figure 1-1: where some pads are, from pin 1.
#[test]
fn pins_carry_the_pads_figure_1_1_gives_them() {
    let chip = description("atmega328p");
    let pin = |package: &str, number: u32| {
        let package = chip.packages.iter().find(|p| p.name == package).unwrap();
        package.pin(&number.to_string()).map(|pads| pads[0].clone())
    };
    assert_eq!(pin("28P3", 1).as_deref(), Some("PC6"));
    assert_eq!(pin("28P3", 7), None, "VCC");
    assert_eq!(pin("32A", 1).as_deref(), Some("PD3"));
    assert_eq!(pin("32A", 19).as_deref(), Some("ADC6"));
    assert_eq!(pin("32A", 20), None, "AREF");
    assert_eq!(pin("28M1", 28).as_deref(), Some("PD2"));
}

/// DS40002061B and DS40002065A figure 1-1: the supply pins of each package.
/// The 32-pin packages have two pins of VCC and three of GND, the 28-pin ones
/// one of VCC and two of GND. No pin is left unconnected, and the bottom pad
/// of the VQFNs has no number.
#[test]
fn supply_pins_are_those_of_figure_1_1() {
    let quad = ["3 GND", "4 VCC", "5 GND", "6 VCC", "18 AVCC", "20 AREF", "21 GND"];
    let dip = ["7 VCC", "8 GND", "20 AVCC", "21 AREF", "22 GND"];
    let m328p = description("atmega328p");
    assert_eq!(supply_pins(&m328p, "32A"), (quad.map(String::from).to_vec(), 32));
    assert_eq!(supply_pins(&m328p, "32M1-A"), (quad.map(String::from).to_vec(), 32));
    let vqfn = ["3 VCC", "4 GND", "16 AVCC", "17 AREF", "18 GND"];
    assert_eq!(supply_pins(&m328p, "28M1"), (vqfn.map(String::from).to_vec(), 28));
    assert_eq!(supply_pins(&m328p, "28P3"), (dip.map(String::from).to_vec(), 28));
    let m168p = description("atmega168p");
    assert_eq!(supply_pins(&m168p, "32A"), (quad.map(String::from).to_vec(), 32));
    assert_eq!(supply_pins(&m168p, "32M1-A"), (quad.map(String::from).to_vec(), 32));
    assert_eq!(supply_pins(&m168p, "28P3"), (dip.map(String::from).to_vec(), 28));
    for chip in [m328p, m168p] {
        assert!(chip.supplies.iter().all(|supply| supply.checked), "{}", chip.name);
    }
}

/// The power supply that the ordering information gives each part:
/// DS40002061B section 38.8 for the ATmega328P, and DS40002065A section 33.3
/// for the ATmega168P, which needs more than the ATmega168PV.
#[test]
fn vcc_is_in_the_range_of_the_ordering_information() {
    let range = |file: &str, part: &str| {
        let chip = description(file);
        let supplies = chip.supplies_of(chip.part(part).unwrap());
        let vcc = supplies.iter().find(|supply| supply.name == "VCC").unwrap();
        vcc.range.map(|range| (range.minimum, range.maximum)).unwrap()
    };
    let volts = |mv| Some(Voltage::from_mv(mv));
    assert_eq!(range("atmega328p", "ATmega328P-PU"), (volts(1800), volts(5500)));
    for package in ["AU", "MU", "PU"] {
        let part = |speed| format!("ATmega168P{speed}{package}");
        assert_eq!(range("atmega168p", &part("V-10")), (volts(1800), volts(5500)));
        assert_eq!(range("atmega168p", &part("-20")), (volts(2700), volts(5500)));
    }
}

/// DS40002061B figure 29-1 for the ATmega328P, and DS40002065A figure 29-1
/// for the ATmega168PV and 29-2 for the ATmega168P.
#[test]
fn the_speed_grades_are_those_of_section_29_3() {
    let m328p = [(1800, 4), (2700, 10), (4500, 20)];
    assert_eq!(speed_grade(&description("atmega328p"), "ATmega328P-PU"), m328p);
    let m168p = description("atmega168p");
    for package in ["AU", "MU", "PU"] {
        let part = |speed| format!("ATmega168P{speed}{package}");
        assert_eq!(speed_grade(&m168p, &part("V-10")), [(1800, 4), (2700, 10)]);
        assert_eq!(speed_grade(&m168p, &part("-20")), [(2700, 10), (4500, 20)]);
    }
}

/// DS40002061B section 1.1.9: ADC6 and ADC7 are pins of no port.
#[test]
fn adc6_and_adc7_belong_to_no_port() {
    let chip = description("atmega328p");
    for name in ["ADC6", "ADC7"] {
        let pad = chip.pad(name).unwrap();
        assert_eq!(pad.port, None);
        assert_eq!(pad.functions[0].peripheral.as_deref(), Some("ADC"));
    }
}

/// DS40002061B section 38.8 and DS40002065A section 33.3: the parts and
/// their packages.
#[test]
fn parts_come_in_the_packages_of_the_ordering_information() {
    let parts = |chip: &str| -> Vec<(String, String)> {
        let chip = description(chip);
        chip.parts.iter().map(|p| (p.name.clone(), p.package.clone())).collect()
    };
    let m328p = parts("atmega328p");
    assert_eq!(m328p.len(), 7);
    assert!(m328p.contains(&("ATmega328P-MMH".into(), "28M1".into())));
    assert!(m328p.contains(&("ATmega328P-PU".into(), "28P3".into())));
    let m168p = parts("atmega168p");
    assert_eq!(m168p.len(), 6);
    assert!(m168p.contains(&("ATmega168PV-10MU".into(), "32M1-A".into())));
    assert!(!m168p.iter().any(|(_, package)| package == "28M1"));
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

fn register(chip: &Chip, peripheral: &str, name: &str) -> microsim_desc::Register {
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

#[test]
fn the_lock_bits_agree_with_the_atdfs() {
    assert_eq!(lock_differences(&description("atmega328p"), &atdf("ATmega328P")), [""; 0]);
    assert_eq!(lock_differences(&description("atmega168p"), &atdf("ATmega168P")), [""; 0]);
}

#[test]
fn the_signatures_agree_with_the_atdfs() {
    for (chip, name) in [("atmega328p", "ATmega328P"), ("atmega168p", "ATmega168P")] {
        let theirs = atdf_signature(&atdf(name));
        assert_eq!(avr_core(&description(chip)).signature, theirs, "{name}");
    }
}

/// DS40002061B table 28-11 and DS40002065A table 28-9: pages of 64 words. The
/// ATDFs give the page in bytes.
#[test]
fn a_flash_page_has_64_words() {
    for (chip, name) in [("atmega328p", "ATmega328P"), ("atmega168p", "ATmega168P")] {
        assert_eq!(avr_core(&description(chip)).page_words, Some(64), "{name}");
        let atdf = atdf(name);
        let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
        assert_eq!(flash.page_size, Some(128), "{name}");
    }
}

/// DS40002061B table 27-14: the ATmega328P's No Read-While-Write section is the
/// last 32 pages, from word 0x3800 to 0x3FFF. DS40002065A table 27-11: the
/// ATmega168P's is the last 16, from 0x1C00 to 0x1FFF. The ATDFs do not give
/// it.
#[test]
fn the_no_read_while_write_sections_are_those_of_tables_27_14_and_27_11() {
    assert_eq!(avr_core(&description("atmega328p")).nrww_words, Some(0x3FFF - 0x3800 + 1));
    assert_eq!(avr_core(&description("atmega168p")).nrww_words, Some(0x1FFF - 0x1C00 + 1));
}

#[test]
fn the_boot_sizes_agree_with_the_atdfs() {
    for (chip, name) in [("atmega328p", "ATmega328P"), ("atmega168p", "ATmega168P")] {
        let chip = description(chip);
        assert_eq!(avr_core(&chip).boot_words, atdf_boot_words(&chip, &atdf(name)), "{name}");
    }
}

/// DS40002061B table 28-10 and DS40002065A table 28-8.
#[test]
fn the_signatures_are_those_of_the_device_id_tables() {
    assert_eq!(avr_core(&description("atmega328p")).signature, [0x1E, 0x95, 0x0F]);
    assert_eq!(avr_core(&description("atmega168p")).signature, [0x1E, 0x94, 0x0B]);
}

/// DS40002061B table 27-13 and DS40002065A table 27-10, by BOOTSZ from 00.
#[test]
fn the_boot_sizes_are_those_of_the_boot_size_tables() {
    assert_eq!(avr_core(&description("atmega328p")).boot_words, [2048, 1024, 512, 256]);
    assert_eq!(avr_core(&description("atmega168p")).boot_words, [1024, 512, 256, 128]);
}

/// DS40002061B and DS40002065A table 28-1: every lock bit is shipped
/// unprogrammed.
#[test]
fn the_lock_bits_are_shipped_unprogrammed() {
    for chip in ["atmega328p", "atmega168p"] {
        let chip = description(chip);
        let locks: Vec<_> = chip.locks.iter().map(|lock| (&lock.name[..], lock.shipped)).collect();
        assert_eq!(locks, [("LOCKBIT", 0xFF)], "{}", chip.name);
    }
}
