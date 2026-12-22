//! The ATmega32U4's description against Microchip's ATDF of it, the witness.
//! Every difference is a mistake in one of the two, and is listed here with
//! the section of Atmel-7766J, the datasheet, that decides which.

mod witness;

use microsim_core::units::Voltage;
use microsim_desc::{Chip, Reset};
use witness::{
    atdf, atdf_boot_words, atdf_signature, avr_core, differences, fuse_differences,
    lock_differences, speed_grade, supply_pins,
};

fn atmega32u4() -> Chip {
    microsim_avr::atmega16u4::atmega32u4().unwrap_or_else(|error| panic!("{error}"))
}

/// The ATmega32U4 as the part `name` is shipped: with its own fuse and lock
/// bit bytes.
fn as_shipped(name: &str) -> Chip {
    let mut chip = atmega32u4();
    let part = chip.part(name).unwrap().clone();
    chip.fuses = chip.fuses_of(&part);
    chip.locks = chip.locks_of(&part);
    chip
}

#[test]
fn the_32u4_differs_from_its_atdf_only_where_the_datasheet_says_so() {
    let expected = [
        // The register summary, chapter 31, has nothing at 0x5C, and section
        // 4.6.1 gives RAMPZ only: EIND is for chips with more flash.
        "ATDF has CPU.EIND at 0x5C",
        // Table 9-1: RESET is vector 1, of no peripheral, and vectors 6, 7, 9
        // and 14 to 16 are reserved.
        "RESET: no peripheral's",
        "Reserved1: no peripheral's",
        "Reserved2: no peripheral's",
        "Reserved3: no peripheral's",
        "Reserved4: no peripheral's",
        "Reserved5: no peripheral's",
        "Reserved6: no peripheral's",
        // Section 2.2: D-, D+ and VBUS are the USB controller's, RESET the
        // chip's and XTAL1 and XTAL2 the oscillator's, on pins of their own.
        // The ATDF has the pins, but lists no signals on them.
        "DM: USB_DEVICE.DM, not in the ATDF",
        "DP: USB_DEVICE.DP, not in the ATDF",
        // Table 10-6: the divided system clock output is CLKO, with the letter
        // O. The ATDF gives it as signal CLK with index 0, as figure 1-1 does.
        "PC7: CPU.CLKO, not in the ATDF",
        // Section 27.5.3: HWB is sampled by the reset logic, which the
        // description gives as the chip's, as RESET. The ATDF gives it to its
        // BOOT_LOAD module.
        "PE2: HWB, not in the ATDF",
        "RESET: RESET, not in the ATDF",
        "VBUS: USB_DEVICE.VBUS, not in the ATDF",
        "XTAL1: CPU.XTAL1, not in the ATDF",
        "XTAL2: CPU.XTAL2, not in the ATDF",
        "PE2: the ATDF's BOOT_LOAD.HWB, not ours",
        "PC7: the ATDF's CPU.CLK0, not ours",
    ];
    assert_eq!(differences(&atmega32u4(), &atdf("ATmega32U4")), expected);
}

/// Table 28-5 gives SUT1..0 and CKSEL3..0 as two fuses. The ATDF has one
/// field of six bits.
const SUT_CKSEL: [&str; 3] = [
    "fuse LOW: CKSEL, not in the ATDF",
    "fuse LOW: SUT, not in the ATDF",
    "fuse LOW: the ATDF's SUT_CKSEL, not ours",
];

/// The ATDF gives the bytes the RC parts are shipped with, tables 28-1, 28-3
/// and 28-5, for every part. The chip's are those of the ATmega32U4-AU and
/// -MU.
#[test]
fn the_fuses_and_lock_bits_differ_from_the_atdf_only_where_the_datasheet_says_so() {
    let atdf = atdf("ATmega32U4");
    let mut expected = vec!["fuse LOW: shipped 0x5E, ATDF Some(82)"];
    expected.extend(SUT_CKSEL);
    expected.push("fuse EXTENDED: shipped 0xF3, ATDF Some(251)");
    assert_eq!(fuse_differences(&atmega32u4(), &atdf), expected);
    let expected = ["lock LOCKBIT: shipped 0xEC, ATDF Some(255)"];
    assert_eq!(lock_differences(&atmega32u4(), &atdf), expected);
}

#[test]
fn the_rc_parts_are_shipped_with_the_atdfs_fuses_and_lock_bits() {
    let atdf = atdf("ATmega32U4");
    for part in ["ATmega32U4RC-AU", "ATmega32U4RC-MU"] {
        assert_eq!(fuse_differences(&as_shipped(part), &atdf), SUT_CKSEL, "{part}");
        assert_eq!(lock_differences(&as_shipped(part), &atdf), [""; 0], "{part}");
    }
}

/// The bytes of fuses or lock bits, by name, as a part is shipped.
fn shipped(bytes: &[microsim_desc::Fuse]) -> Vec<(&str, u32)> {
    bytes.iter().map(|byte| (&byte.name[..], byte.shipped)).collect()
}

/// Tables 28-3 to 28-5: the fuse bytes' default values, low, high and
/// extended, of the ATmega32U4 and the ATmega32U4RC. Table 28-1: the lock
/// bits'.
#[test]
fn the_parts_are_shipped_as_tables_28_1_to_28_5_give() {
    for (part, low, extended, lock) in [
        ("ATmega32U4-AU", 0x5E, 0xF3, 0xEC),
        ("ATmega32U4-MU", 0x5E, 0xF3, 0xEC),
        ("ATmega32U4RC-AU", 0x52, 0xFB, 0xFF),
        ("ATmega32U4RC-MU", 0x52, 0xFB, 0xFF),
    ] {
        let chip = as_shipped(part);
        let expected = [("LOW", low), ("HIGH", 0x99), ("EXTENDED", extended)];
        assert_eq!(shipped(&chip.fuses), expected, "{part}");
        assert_eq!(shipped(&chip.locks), [("LOCKBIT", lock)], "{part}");
    }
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

/// Table 28-5, note 1: the ATmega32U4 is shipped to run from the low power
/// crystal oscillator, and the ATmega32U4RC from the internal RC oscillator,
/// both divided by 8 with the same start-up time. Table 28-3: only the
/// ATmega32U4 is shipped with HWBE programmed. Table 28-4: both are shipped
/// with JTAG on and the largest boot section.
#[test]
fn the_32u4_is_shipped_for_a_crystal_and_the_32u4rc_for_the_rc_oscillator() {
    for (part, cksel, hwbe) in [("ATmega32U4-AU", 0b1110, 0), ("ATmega32U4RC-AU", 0b0010, 1)] {
        let chip = as_shipped(part);
        assert_eq!(fuse(&chip, "CKSEL"), cksel, "{part}");
        assert_eq!(fuse(&chip, "HWBE"), hwbe, "{part}");
        assert_eq!(fuse(&chip, "SUT"), 0b01, "{part}");
        assert_eq!(fuse(&chip, "CKDIV8"), 0, "{part}");
        assert_eq!(fuse(&chip, "JTAGEN"), 0, "{part}");
        assert_eq!(fuse(&chip, "BOOTSZ"), 0b00, "{part}");
        assert_eq!(fuse(&chip, "BOOTRST"), 1, "{part}");
    }
}

/// Section 28.3.
#[test]
fn the_signature_is_that_of_section_28_3() {
    let chip = atmega32u4();
    assert_eq!(avr_core(&chip).signature, [0x1E, 0x95, 0x87]);
    assert_eq!(avr_core(&chip).signature, atdf_signature(&atdf("ATmega32U4")));
}

/// Table 27-8, by BOOTSZ from 00.
#[test]
fn the_boot_sizes_are_those_of_table_27_8() {
    let chip = atmega32u4();
    assert_eq!(avr_core(&chip).boot_words, [2048, 1024, 512, 256]);
    assert_eq!(avr_core(&chip).boot_words, atdf_boot_words(&chip, &atdf("ATmega32U4")));
}

/// Table 28-11: the flash has 256 pages of 64 words. The ATDF gives the page in
/// bytes.
#[test]
fn a_flash_page_has_64_words_as_in_table_28_11() {
    assert_eq!(avr_core(&atmega32u4()).page_words, Some(64));
    let atdf = atdf("ATmega32U4");
    let flash = atdf.address_space("prog").unwrap().segment("FLASH").unwrap();
    assert_eq!(flash.page_size, Some(128));
}

/// Table 27-9: the No Read-While-Write section is the last 32 pages, from word
/// 0x3800 to 0x3FFF. The ATDF does not give it.
#[test]
fn the_no_read_while_write_section_is_that_of_table_27_9() {
    assert_eq!(avr_core(&atmega32u4()).nrww_words, Some(0x3FFF - 0x3800 + 1));
}

/// Sections 5.1 to 5.3 and figure 5-2: 32K bytes of flash, 2.5K bytes of SRAM
/// after the registers, and 1K bytes of EEPROM.
#[test]
fn the_memories_are_those_of_sections_5_1_to_5_3() {
    let chip = atmega32u4();
    let size = |name: &str| {
        let memory = chip.memories.iter().find(|m| m.name == name).unwrap();
        (memory.start, memory.size.unwrap())
    };
    assert_eq!(size("flash"), (0, 0x8000));
    assert_eq!(size("sram"), (0x0100, 0x0A00));
    assert_eq!(size("eeprom"), (0, 0x0400));
}

fn register(chip: &Chip, peripheral: &str, name: &str) -> microsim_desc::Register {
    let peripheral = chip.peripheral(peripheral).unwrap();
    peripheral.registers.iter().find(|r| r.name == name).unwrap().clone()
}

/// Section 4.6: the stack pointer starts at the last address of SRAM, 0x0AFF
/// in figure 5-2. The table in section 4.6 gives 0x20FF, which is past the
/// end of data memory.
#[test]
fn the_stack_pointer_starts_at_the_end_of_sram() {
    let chip = atmega32u4();
    let sp = register(&chip, "CPU", "SP");
    assert_eq!(sp.reset, Reset { value: 0x0AFF, defined: 0xFFFF });
    assert_eq!(sp.byte_names, ["SPL", "SPH"]);
}

/// Section 33.2: the parts and their packages.
#[test]
fn parts_come_in_the_packages_of_the_ordering_information() {
    let chip = atmega32u4();
    let parts: Vec<_> = chip.parts.iter().map(|p| (&p.name[..], &p.package[..])).collect();
    let expected = [
        ("ATmega32U4-AU", "44ML"),
        ("ATmega32U4-MU", "44PW"),
        ("ATmega32U4RC-AU", "44ML"),
        ("ATmega32U4RC-MU", "44PW"),
    ];
    assert_eq!(parts, expected);
}

/// Figure 1-1: both packages have the same pins, which carry every pad.
#[test]
fn both_packages_carry_every_pad() {
    let chip = atmega32u4();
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
    let chip = atmega32u4();
    let package = chip.packages.iter().find(|p| p.name == "44ML").unwrap();
    let pin = |number: u32| package.pin(&number.to_string()).map(|pads| &pads[0][..]);
    assert_eq!(pin(1), Some("PE6"));
    assert_eq!(pin(2), None, "UVCC");
    assert_eq!(pin(3), Some("DM"));
    assert_eq!(pin(13), Some("RESET"));
    assert_eq!(pin(32), Some("PC7"));
    assert_eq!(pin(33), Some("PE2"));
    assert_eq!(pin(42), None, "AREF");
}

/// Atmel-7766J figure 1-1, which is of both packages: the supply pins. The
/// USB pads have UVCC, UGND and UCAP of their own. No pin is left
/// unconnected.
#[test]
fn supply_pins_are_those_of_figure_1_1() {
    let chip = atmega32u4();
    let pins = [
        "2 UVCC", "5 UGND", "6 UCAP", "14 VCC", "15 GND", "23 GND", "24 AVCC", "34 VCC", "35 GND",
        "42 AREF", "43 GND", "44 AVCC",
    ];
    for package in ["44ML", "44PW"] {
        assert_eq!(supply_pins(&chip, package), (pins.map(String::from).to_vec(), 44));
    }
    assert!(chip.supplies.iter().all(|supply| supply.checked));
}

/// Atmel-7766J section 33.2.
#[test]
fn vcc_is_in_the_range_of_the_ordering_information() {
    let chip = atmega32u4();
    let range = |part: &str| {
        let supplies = chip.supplies_of(chip.part(part).unwrap());
        let vcc = supplies.iter().find(|supply| supply.name == "VCC").unwrap();
        vcc.range.map(|range| (range.minimum, range.maximum)).unwrap()
    };
    let volts = |mv| Some(Voltage::from_mv(mv));
    assert_eq!(range("ATmega32U4-AU"), (volts(2700), volts(5500)));
}

/// Atmel-7766J section 29.6, figure 29-2, and page 1.
#[test]
fn the_speed_grades_are_those_of_section_29_6() {
    let chip = atmega32u4();
    for part in ["ATmega32U4-AU", "ATmega32U4RC-AU"] {
        assert_eq!(speed_grade(&chip, part), [(2700, 8), (4500, 16)], "{part}");
    }
}

/// Section 2.2: the port pins that the packages have: all of port B and D,
/// PC7 and PC6, PE6 and PE2, and PF7 to PF4, PF1 and PF0.
#[test]
fn the_ports_have_the_pins_of_section_2_2() {
    let chip = atmega32u4();
    for (port, bits) in
        [("PORTB", 0xFF), ("PORTC", 0xC0), ("PORTD", 0xFF), ("PORTE", 0x44), ("PORTF", 0xF3)]
    {
        let pads = chip.pads.iter().filter_map(|pad| pad.port.as_ref());
        let pinned = pads.filter(|bit| bit.peripheral == port).fold(0, |bits, b| bits | 1 << b.bit);
        assert_eq!(pinned, bits, "{port}");
    }
}

/// Sections 2.2.8 to 2.2.16: RESET, XTAL1, XTAL2, D-, D+ and VBUS are pins of
/// their own, of no port.
#[test]
fn reset_the_oscillator_and_usb_have_pins_of_no_port() {
    let chip = atmega32u4();
    for name in ["RESET", "XTAL1", "XTAL2", "DM", "DP", "VBUS"] {
        assert_eq!(chip.pad(name).unwrap().port, None, "{name}");
    }
}

/// Table 9-1: the vectors and their numbers, from 1 for RESET. The family
/// file takes 1 away, so they are the vectors' indices.
#[test]
fn interrupts_are_the_vectors_of_table_9_1() {
    let chip = atmega32u4();
    let number = |peripheral: &str, name: &str| {
        let peripheral = chip.peripheral(peripheral).unwrap();
        peripheral.interrupts.iter().find(|i| i.name == name).unwrap().number + 1
    };
    assert_eq!(number("EXINT", "INT0"), 2);
    assert_eq!(number("EXINT", "INT3"), 5);
    assert_eq!(number("EXINT", "INT6"), 8);
    assert_eq!(number("EXINT", "PCINT0"), 10);
    assert_eq!(number("USB_DEVICE", "GEN"), 11);
    assert_eq!(number("WDT", "WDT"), 13);
    assert_eq!(number("TC1", "CAPT"), 17);
    assert_eq!(number("TC0", "OVF"), 24);
    assert_eq!(number("USART1", "RX"), 26);
    assert_eq!(number("EEPROM", "EE_READY"), 31);
    assert_eq!(number("CPU", "SPM_READY"), 38);
    assert_eq!(number("TC4", "FPF"), 43);
}

/// Sections 7.9.2 and 7.9.3: each bit of PRR0 and PRR1 stops a peripheral's
/// clock when set, and both are 0 after reset. The ATDF names the same bits.
#[test]
fn power_reduction_bits_gate_their_peripherals() {
    let chip = atmega32u4();
    let atdf = atdf("ATmega32U4");
    let registers = &atdf.module("CPU").unwrap().register_groups[0].registers;
    let expected = [
        ("TWI", "PRR0", 7, "PRTWI"),
        ("TC0", "PRR0", 5, "PRTIM0"),
        ("TC1", "PRR0", 3, "PRTIM1"),
        ("SPI", "PRR0", 2, "PRSPI"),
        ("ADC", "PRR0", 0, "PRADC"),
        ("USB_DEVICE", "PRR1", 7, "PRUSB"),
        ("TC4", "PRR1", 4, "PRTIM4"),
        ("TC3", "PRR1", 3, "PRTIM3"),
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

/// Sections 6.5.1, 6.11.1 to 6.11.4 and 8.11: what a fuse, the cause of the
/// reset or the clocks decide is undefined.
#[test]
fn bits_that_depend_on_fuses_resets_or_clocks_are_undefined() {
    let chip = atmega32u4();
    assert_eq!(register(&chip, "CPU", "CLKPR").reset.defined, 0xF0);
    assert_eq!(register(&chip, "CPU", "MCUSR").reset.defined, 0xC0);
    assert_eq!(register(&chip, "CPU", "OSCCAL").reset.defined, 0x00);
    assert_eq!(register(&chip, "CPU", "CLKSEL0").reset, Reset { value: 0, defined: 0x02 });
    assert_eq!(register(&chip, "CPU", "CLKSEL1").reset, Reset { value: 0x20, defined: 0xF0 });
    assert_eq!(register(&chip, "CPU", "CLKSTA").reset, Reset { value: 0, defined: 0xFC });
}

/// Section 5.3.2: EEAR is undefined after reset, and bits 15 to 12 read as
/// zero.
#[test]
fn the_eeprom_address_is_undefined_after_reset() {
    let eear = register(&atmega32u4(), "EEPROM", "EEAR");
    assert_eq!(eear.reset, Reset { value: 0, defined: 0xF000 });
    assert_eq!(eear.byte_names, ["EEARL", "EEARH"]);
}

/// Sections 18.11.2 and 18.11.4: the USART's registers whose reset value is
/// not 0.
#[test]
fn registers_that_reset_to_other_than_zero() {
    let chip = atmega32u4();
    assert_eq!(register(&chip, "USART1", "UCSR1A").reset.value, 0x20);
    assert_eq!(register(&chip, "USART1", "UCSR1C").reset.value, 0x06);
    assert_eq!(register(&chip, "USART1", "UCSR1D").reset.value, 0x00);
}

/// Everything is checked but the peripherals that no model takes yet, which
/// are drafted from the ATDF.
#[test]
fn only_the_peripherals_no_model_takes_are_unchecked() {
    let expected = ["AC", "ADC"].map(|name| format!("peripheral {name}"));
    assert_eq!(atmega32u4().unchecked(), expected);
}
