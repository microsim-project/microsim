//! The ATmega328P's and 168P's descriptions against Microchip's ATDFs of
//! them, the witnesses. Every difference is a mistake in one of the two, and
//! is listed here with the section of the datasheet that decides which:
//! DS40002061B for the 328P and DS40002065A for the 168P.

use microsim_chipdesc::{Chip, Core, Fuse, Reset};

/// A chip's description, as the crate builds it, such as `"atmega328p"`'s.
fn description(chip: &str) -> Chip {
    let chip = match chip {
        "atmega328p" => microsim_avr::atmega48::atmega328p(),
        "atmega168p" => microsim_avr::atmega48::atmega168p(),
        _ => panic!("no description of {chip}"),
    };
    chip.unwrap_or_else(|error| panic!("{error}"))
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

    for variant in &atdf.variants {
        let package = package_name(&variant.package);
        match chip.parts.iter().find(|part| part.name == variant.ordercode) {
            None => differences.push(format!("ATDF has part {}", variant.ordercode)),
            Some(part) if part.package != package => differences
                .push(format!("part {}: {}, ATDF {}", part.name, part.package, variant.package)),
            Some(_) => {}
        }
    }
    for part in &chip.parts {
        if !atdf.variants.iter().any(|variant| variant.ordercode == part.name) {
            differences.push(format!("part {}: not in the ATDF", part.name));
        }
    }

    for pinout in &atdf.pinouts {
        let name = package_name(&pinout.name);
        let Some(package) = chip.packages.iter().find(|package| package.name == name) else {
            differences.push(format!("ATDF has package {}", pinout.name));
            continue;
        };
        let theirs: Vec<(u32, Vec<String>)> = pinout
            .pins
            .iter()
            .filter(|(_, pad)| !UNDESCRIBED.contains(&&pad[..]))
            .map(|(pin, pad)| (pin.parse().unwrap(), vec![pad.clone()]))
            .collect();
        if package.pins != theirs {
            differences.push(format!("package {name}: pins differ from the ATDF's"));
        }
    }
    for package in &chip.packages {
        if !atdf.pinouts.iter().any(|pinout| package_name(&pinout.name) == package.name) {
            differences.push(format!("package {}: not in the ATDF", package.name));
        }
    }
    differences
}

/// Where the fuse bytes differ: their addresses, sizes, shipped values and
/// fields.
fn fuse_differences(chip: &Chip, atdf: &microsim_atdf::Device) -> Vec<String> {
    byte_differences(&chip.fuses, "fuse", atdf, "FUSE")
}

/// Where the lock bit bytes differ, as for the fuses.
fn lock_differences(chip: &Chip, atdf: &microsim_atdf::Device) -> Vec<String> {
    byte_differences(&chip.locks, "lock", atdf, "LOCKBIT")
}

/// Where the bytes `ours`, described as fuses are, differ from the registers of the ATDF's module
/// `module`. `what` names them in the differences.
fn byte_differences(
    ours: &[Fuse],
    what: &str,
    atdf: &microsim_atdf::Device,
    module: &str,
) -> Vec<String> {
    let mut differences = Vec::new();
    let module = atdf.module(module).unwrap();
    let theirs: Vec<_> = module.register_groups.iter().flat_map(|group| &group.registers).collect();
    for fuse in ours {
        let name = &fuse.name;
        let Some(their) = theirs.iter().find(|their| their.name == fuse.name) else {
            differences.push(format!("{what} {name}: not in the ATDF"));
            continue;
        };
        if (their.offset, their.size * 8) != (fuse.address, fuse.size) {
            differences
                .push(format!("{what} {name}: at {}, ATDF at {}", fuse.address, their.offset));
        }
        if their.initial != Some(fuse.shipped) {
            differences.push(format!(
                "{what} {name}: shipped {:#X}, ATDF {:?}",
                fuse.shipped, their.initial
            ));
        }
        for field in &fuse.fields {
            if !their.bitfields.iter().any(|b| b.name == field.name && b.mask == field.mask()) {
                differences.push(format!("{what} {name}: {}, not in the ATDF", field.name));
            }
        }
        for bitfield in &their.bitfields {
            if !fuse.fields.iter().any(|f| f.name == bitfield.name && f.mask() == bitfield.mask) {
                differences.push(format!("{what} {name}: the ATDF's {}, not ours", bitfield.name));
            }
        }
    }
    for their in &theirs {
        if !ours.iter().any(|fuse| fuse.name == their.name) {
            differences.push(format!("ATDF has {what} {}", their.name));
        }
    }
    differences
}

/// What the ATDFs' pinouts give that the descriptions leave out: supplies,
/// and the ADC's reference, as the STM32C031's leave out VREF+.
const UNDESCRIBED: [&str; 4] = ["GND", "VCC", "AVCC", "AREF"];

/// The datasheets' name for a package, the drawing code of the ordering
/// information, where the ATDF names it by its type.
fn package_name(atdf: &str) -> &str {
    match atdf {
        "TQFP32" => "32A",
        "QFN32" => "32M1-A",
        "QFN28" => "28M1",
        "PDIP28" => "28P3",
        other => other,
    }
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
        package.pins.iter().find(|(pin, _)| *pin == number).map(|(_, pads)| pads[0].clone())
    };
    assert_eq!(pin("28P3", 1).as_deref(), Some("PC6"));
    assert_eq!(pin("28P3", 7), None, "VCC");
    assert_eq!(pin("32A", 1).as_deref(), Some("PD3"));
    assert_eq!(pin("32A", 19).as_deref(), Some("ADC6"));
    assert_eq!(pin("32A", 20), None, "AREF");
    assert_eq!(pin("28M1", 28).as_deref(), Some("PD2"));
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

#[test]
fn the_lock_bits_agree_with_the_atdfs() {
    assert_eq!(lock_differences(&description("atmega328p"), &atdf("ATmega328P")), [""; 0]);
    assert_eq!(lock_differences(&description("atmega168p"), &atdf("ATmega168P")), [""; 0]);
}

/// The AVR core of a description.
fn avr_core(chip: &Chip) -> &microsim_chipdesc::AvrCore {
    match &chip.core {
        Core::Avr(core) => core,
        Core::Arm(_) => panic!("{} is not an AVR", chip.name),
    }
}

#[test]
fn the_signatures_agree_with_the_atdfs() {
    for (chip, name) in [("atmega328p", "ATmega328P"), ("atmega168p", "ATmega168P")] {
        let atdf = atdf(name);
        let theirs: Vec<u8> = (0..3)
            .map(|byte| {
                let value = atdf.property("SIGNATURES", &format!("SIGNATURE{byte}")).unwrap();
                u8::from_str_radix(value.trim_start_matches("0x"), 16).unwrap()
            })
            .collect();
        assert_eq!(avr_core(&description(chip)).signature, theirs, "{name}");
    }
}

/// The ATDFs give the boot sizes as captions of BOOTSZ's values, such as
/// "Boot Flash size=256 words start address=$3F00".
#[test]
fn the_boot_sizes_agree_with_the_atdfs() {
    for (chip, name) in [("atmega328p", "ATmega328P"), ("atmega168p", "ATmega168P")] {
        let atdf = atdf(name);
        let fuse = atdf.module("FUSE").unwrap();
        let mut bitfields = fuse.register_groups[0].registers.iter().flat_map(|r| &r.bitfields);
        let bootsz = bitfields.find(|bitfield| bitfield.name == "BOOTSZ").unwrap();
        let group = bootsz.values.as_deref().unwrap();
        let values = &fuse.value_groups.iter().find(|g| g.name == group).unwrap().values;
        let chip = description(chip);
        let flash = chip.memories.iter().find(|memory| memory.name == "flash").unwrap();
        let flash_words = flash.size.unwrap() / 2;
        let mut theirs = vec![0; values.len()];
        for value in values {
            let caption = value.caption.as_deref().unwrap();
            let size = caption.split("size=").nth(1).unwrap().split(' ').next().unwrap();
            let size: u32 = size.parse().unwrap();
            let start = caption.split('$').nth(1).unwrap();
            assert_eq!(u32::from_str_radix(start, 16).unwrap(), flash_words - size, "{caption}");
            theirs[value.value as usize] = size;
        }
        assert_eq!(avr_core(&chip).boot_words, theirs, "{name}");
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
