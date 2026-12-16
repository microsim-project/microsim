//! Tests of the STM8S descriptions against the datasheets.

use microsim_chipdesc::{Chip, Core, Register, Reset, Stm8Core};

use super::{stm8s003, stm8s103};

/// The chips described, each with its datasheet.
fn chips() -> [(&'static str, Chip); 2] {
    [("DS6120", stm8s103().unwrap()), ("DS7147", stm8s003().unwrap())]
}

/// The register at `address`, with its peripheral's name.
fn at(chip: &Chip, address: u32) -> (&str, &Register) {
    chip.peripherals
        .iter()
        .flat_map(|peripheral| {
            peripheral.registers.iter().map(move |register| (peripheral.name.as_str(), register))
        })
        .find(|(_, register)| register.address == address)
        .unwrap_or_else(|| panic!("no register at {address:#06X}"))
}

/// A reset value with every bit defined.
fn defined(value: u32) -> Reset {
    Reset { value, defined: 0xFF }
}

/// What the models use is checked: the core, the memories, the parts, the
/// pads and packages, and the peripherals that are modelled. The others fault
/// when the firmware touches them.
#[test]
fn what_the_models_use_is_checked() {
    for (_, chip) in chips() {
        let unchecked = chip.unchecked();
        for modelled in ["PA", "PB", "PC", "PD", "PE", "PF", "EXTI", "CLK", "CFG", "ITC"] {
            let peripheral = format!("peripheral {modelled}");
            let registers = format!("register {modelled}.");
            assert!(
                !unchecked.iter().any(|line| *line == peripheral || line.starts_with(&registers)),
                "{} has {modelled} unchecked",
                chip.name
            );
        }
        assert!(
            unchecked.iter().all(|line| line.starts_with("peripheral ")),
            "{}: {unchecked:?}",
            chip.name
        );
    }
}

// DS6120 rev 15 table 9 and DS7147 rev 10 table 10: SPH 0x03 and SPL 0xFF.
#[test]
fn the_stack_pointer_starts_at_the_top_of_ram() {
    for (_, chip) in chips() {
        assert_eq!(chip.core, Core::Stm8(Stm8Core { sp_reset: 0x03FF, checked: true }));
        let ram = chip.memories.iter().find(|memory| memory.name == "ram").unwrap();
        assert_eq!((ram.start, ram.size), (0x0000, Some(0x400)));
    }
}

// DS6120 rev 15 section 6.1 gives the STM8S103 640 bytes of data EEPROM and a
// unique ID. DS7147 rev 10 table 7 gives the STM8S003 128 bytes, and its
// figure 6 no unique ID.
#[test]
fn the_stm8s003_has_less_eeprom_and_no_unique_id() {
    let [(_, s103), (_, s003)] = chips();
    let size = |chip: &Chip, name: &str| {
        chip.memories.iter().find(|memory| memory.name == name).map(|memory| memory.size)
    };
    assert_eq!(size(&s103, "eeprom"), Some(Some(640)));
    assert_eq!(size(&s003, "eeprom"), Some(Some(128)));
    assert_eq!(size(&s103, "uid"), Some(Some(12)));
    assert_eq!(size(&s003, "uid"), None);
}

// DS6120 rev 15 figure 62: the digit after the pin count is the program
// memory's size, 2 for 4 Kbytes and 3 for 8 Kbytes.
#[test]
fn the_stm8s103f2_has_half_the_flash_of_the_f3() {
    let chip = stm8s103().unwrap();
    for part in &chip.parts {
        let flash = if part.name.starts_with("STM8S103F2") { 0x1000 } else { 0x2000 };
        assert_eq!(part.memory["flash"], flash, "{}", part.name);
    }
}

// DS6120 rev 15 table 7 and DS7147 rev 10 table 8: the ports' registers, five
// each from 0x5000.
#[test]
fn the_ports_are_five_registers_each_from_0x5000() {
    for (_, chip) in chips() {
        for (index, port) in ["PA", "PB", "PC", "PD", "PE", "PF"].into_iter().enumerate() {
            for (offset, name) in ["ODR", "IDR", "DDR", "CR1", "CR2"].into_iter().enumerate() {
                let (peripheral, register) = at(&chip, 0x5000 + 5 * index as u32 + offset as u32);
                assert_eq!((peripheral, register.name.as_str()), (port, name));
            }
        }
    }
}

// RM0016 rev 14 table 24: the input register's reset value depends on the
// pins, and note 1 gives PD_CR1 the reset value 0x02, PD1's pull-up for SWIM.
#[test]
fn port_d_starts_with_a_pull_up_and_inputs_are_undefined() {
    for (_, chip) in chips() {
        assert_eq!(at(&chip, 0x5012).1.reset, defined(0x02));
        assert_eq!(at(&chip, 0x5003).1.reset, defined(0x00));
        assert_eq!(at(&chip, 0x5001).1.reset.defined, 0x00);
    }
}

// DS6120 rev 15 table 8 and RM0016 rev 14 table 19: the clock controller's
// registers and their reset values.
#[test]
fn the_clock_controller_is_at_0x50c0() {
    let expected = [
        (0x50C0, "ICKR", 0x01),
        (0x50C1, "ECKR", 0x00),
        (0x50C3, "CMSR", 0xE1),
        (0x50C4, "SWR", 0xE1),
        (0x50C6, "CKDIVR", 0x18),
        (0x50C7, "PCKENR1", 0xFF),
        (0x50C8, "CSSR", 0x00),
        (0x50C9, "CCOR", 0x00),
        (0x50CA, "PCKENR2", 0xFF),
        (0x50CC, "HSITRIMR", 0x00),
    ];
    for (_, chip) in chips() {
        for (address, name, reset) in expected {
            let (peripheral, register) = at(&chip, address);
            assert_eq!((peripheral, register.name.as_str()), ("CLK", name));
            assert_eq!(register.reset, defined(reset), "{name}");
        }
        assert_eq!(at(&chip, 0x50C5).1.reset.defined, 0x00);
        assert_eq!(at(&chip, 0x50CD).1.reset, Reset { value: 0x00, defined: 0x01 });
    }
}

// DS6120 rev 15 table 2 and RM0016 rev 14 tables 17 and 18: the peripheral
// clock gates, all on after reset.
#[test]
fn each_gate_is_the_bit_the_datasheet_gives() {
    let expected = [
        ("TIM1", "PCKENR1", 7),
        ("TIM2", "PCKENR1", 5),
        ("TIM4", "PCKENR1", 4),
        ("UART1", "PCKENR1", 3),
        ("SPI", "PCKENR1", 1),
        ("I2C", "PCKENR1", 0),
        ("ADC1", "PCKENR2", 3),
        ("AWU", "PCKENR2", 2),
    ];
    for (_, chip) in chips() {
        for (name, register, bit) in expected {
            let gate = chip.peripheral(name).unwrap().gate.as_ref().unwrap();
            assert_eq!((gate.peripheral.as_str(), gate.register.as_str()), ("CLK", register));
            assert_eq!(gate.bit, bit, "{name}");
            assert!(gate.on_when_set && gate.on_at_reset, "{name}");
        }
    }
}

// DS6120 rev 15 table 9 and DS7147 rev 10 table 10: CFG_GCR at 0x7F60 and the
// eight software priority registers from 0x7F70, which reset to 0xFF, level 3
// for every interrupt (RM0016 rev 14 section 6.9.2).
#[test]
fn the_priorities_reset_to_level_3() {
    for (_, chip) in chips() {
        let (peripheral, register) = at(&chip, 0x7F60);
        assert_eq!((peripheral, register.name.as_str()), ("CFG", "GCR"));
        assert_eq!(register.reset, defined(0x00));
        for n in 0..8 {
            let (peripheral, register) = at(&chip, 0x7F70 + n);
            assert_eq!((peripheral, register.name.clone()), ("ITC", format!("SPR{}", n + 1)));
            assert_eq!(register.reset, defined(0xFF));
        }
    }
}

// DS6120 rev 15 table 10 and DS7147 rev 10 table 11: the IRQ numbers.
#[test]
fn the_interrupts_are_numbered_as_the_datasheet_has_them() {
    let expected = [
        ("EXTI", "TLI", 0),
        ("AWU", "global", 1),
        ("CLK", "global", 2),
        ("EXTI", "PA", 3),
        ("EXTI", "PB", 4),
        ("EXTI", "PC", 5),
        ("EXTI", "PD", 6),
        ("EXTI", "PE", 7),
        ("SPI", "global", 10),
        ("TIM1", "update", 11),
        ("TIM1", "capture_compare", 12),
        ("TIM2", "update", 13),
        ("TIM2", "capture_compare", 14),
        ("UART1", "tx", 17),
        ("UART1", "rx", 18),
        ("I2C", "global", 19),
        ("ADC1", "global", 22),
        ("TIM4", "update", 23),
        ("FLASH", "global", 24),
    ];
    for (_, chip) in chips() {
        let mut interrupts: Vec<_> = chip
            .peripherals
            .iter()
            .flat_map(|peripheral| {
                peripheral.interrupts.iter().map(move |interrupt| {
                    (peripheral.name.as_str(), interrupt.name.as_str(), interrupt.number)
                })
            })
            .collect();
        interrupts.sort_by_key(|interrupt| interrupt.2);
        assert_eq!(interrupts, expected);
    }
}

// DS7147 rev 10 table 9: the STM8S003's SPI CRC registers reset to 0x00 and its
// I2C_SR3 to 0x00, where DS6120 rev 15 table 8 gives 0xFF and 0x0X.
#[test]
fn the_stm8s003_resets_some_registers_differently() {
    let [(_, s103), (_, s003)] = chips();
    for address in [0x5206, 0x5207] {
        assert_eq!(at(&s103, address).1.reset, defined(0xFF));
        assert_eq!(at(&s003, address).1.reset, defined(0x00));
    }
    assert_eq!(at(&s103, 0x5219).1.reset, Reset { value: 0x00, defined: 0xF0 });
    assert_eq!(at(&s003, 0x5219).1.reset, defined(0x00));
}

// DS6120 rev 15 table 6 and figures 5 and 6, and DS7147 rev 10 table 6 and
// figures 4 and 5: the 20-pin packages.
#[test]
fn the_20_pin_packages_carry_the_same_pads() {
    let tssop = [
        "PD4", "PD5", "PD6", "NRST", "PA1", "PA2", "", "", "", "PA3", "PB5", "PB4", "PC3", "PC4",
        "PC5", "PC6", "PC7", "PD1", "PD2", "PD3",
    ];
    for (_, chip) in chips() {
        let package = |name: &str| chip.packages.iter().find(|p| p.name == name).unwrap();
        for (pin, pads) in &package("TSSOP20").pins {
            assert_eq!(pads, &[tssop[*pin as usize - 1]], "pin {pin}");
        }
        assert_eq!(package("TSSOP20").pins.len(), 17);
        // The UFQFPN20's pin n carries what the TSSOP20's pin n + 3 does.
        for (pin, pads) in &package("UFQFPN20").pins {
            assert_eq!(pads, &[tssop[(*pin as usize + 2) % 20]], "pin {pin}");
        }
        assert_eq!(package("UFQFPN20").pins.len(), 17);
    }
    let chip = stm8s103().unwrap();
    let so20 = chip.packages.iter().find(|package| package.name == "SO20").unwrap();
    let tssop20 = chip.packages.iter().find(|package| package.name == "TSSOP20").unwrap();
    assert_eq!(so20.pins, tssop20.pins);
}

// DS6120 rev 15 tables 6 and 14: PC3 carries TIM1_CH3, and TLI and TIM1_CH1N
// with AFR3 and AFR7, and has an external interrupt.
#[test]
fn a_pad_carries_its_remapped_functions_too() {
    for (_, chip) in chips() {
        let pad = chip.pad("PC3").unwrap();
        let functions: Vec<_> = pad
            .functions
            .iter()
            .map(|function| {
                format!("{}.{}", function.peripheral.as_ref().unwrap(), function.signal)
            })
            .collect();
        assert_eq!(functions, ["TIM1.CH3", "EXTI.TLI", "TIM1.CH1N", "EXTI.PC"]);
        assert_eq!(
            pad.port.as_ref().map(|port| (port.peripheral.as_str(), port.bit)),
            Some(("PC", 3))
        );
    }
}

// DS6120 rev 15 and DS7147 rev 10, table 6: every pad of a port has an
// external interrupt, but for the STM8S103F3's PB4 and PB5.
//
// Not settled: DS7147 gives the STM8S003F3's PB4 and PB5 an external
// interrupt, and DS6120 does not. RM0016 rev 14 section 6.6 has them on
// PB[7:0], and on PA[6:2] only, without PA1.
#[test]
fn the_pads_with_an_external_interrupt_are_those_of_the_pin_description() {
    for (name, chip) in chips() {
        let pads: Vec<_> = chip
            .pads
            .iter()
            .filter(|pad| pad.port.is_some())
            .filter(|pad| !pad.functions.iter().any(|function| function.signal == pad.name[..2]))
            .map(|pad| &pad.name[..])
            .collect();
        let without: &[&str] = if name == "DS6120" { &["PB4", "PB5"] } else { &[] };
        assert_eq!(pads, without, "{name}");
    }
}
