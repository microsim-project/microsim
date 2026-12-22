//! Tests of the STM8S descriptions against the datasheets.

use microsim_desc::{Chip, Core, Register, Reset, Stm8Core};

use super::{stm8s003, stm8s103, stm8s105, stm8s207};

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
            let number: usize = pin.parse().unwrap();
            assert_eq!(pads, &[tssop[number - 1]], "pin {pin}");
        }
        assert_eq!(package("TSSOP20").pins.len(), 17);
        // The UFQFPN20's pin n carries what the TSSOP20's pin n + 3 does.
        for (pin, pads) in &package("UFQFPN20").pins {
            let number: usize = pin.parse().unwrap();
            assert_eq!(pads, &[tssop[(number + 2) % 20]], "pin {pin}");
        }
        assert_eq!(package("UFQFPN20").pins.len(), 17);
    }
    let chip = stm8s103().unwrap();
    let so20 = chip.packages.iter().find(|package| package.name == "SO20").unwrap();
    let tssop20 = chip.packages.iter().find(|package| package.name == "TSSOP20").unwrap();
    assert_eq!(so20.pins, tssop20.pins);
}

/// The supplies on the pins of `package`, as `(pin, name)`, in the order of
/// the pins.
fn supplies(chip: &Chip, package: &str) -> Vec<(String, String)> {
    let package = chip.packages.iter().find(|candidate| candidate.name == package).unwrap();
    package.supplies.iter().map(|(pin, names)| (pin.clone(), names.join("/"))).collect()
}

/// `pins` as [`supplies`] gives them.
fn supply_pins(pins: &[(u32, &str)]) -> Vec<(String, String)> {
    pins.iter().map(|&(pin, name)| (pin.to_string(), name.to_owned())).collect()
}

/// The pins that each package of `chip` has, and those of them that are not
/// connected.
fn counts(chip: &Chip) -> Vec<(&str, usize, &[String])> {
    let packages = chip.packages.iter();
    packages.map(|package| (&package.name[..], package.count, &package.unconnected[..])).collect()
}

// DS6120 rev 15 table 6 and figures 5 and 6, and DS7147 rev 10 table 6 and
// figures 4 and 5: VSS, VCAP and VDD are on pins 7, 8 and 9 of the TSSOP20
// and the SO20 and on pins 4, 5 and 6 of the UFQFPN20. Every pin carries a
// pad or a supply.
/// "Standard operating voltage": DS6120 rev 15 and DS7147 rev 10 table 19, and
/// DS5855 rev 16 and DS5839 rev 13 table 18.
#[test]
fn vdd_is_2_95_to_5_5_volts() {
    let others = [("STM8S105", stm8s105().unwrap()), ("STM8S207", stm8s207().unwrap())];
    for (name, chip) in chips().into_iter().chain(others) {
        let vdd = chip.supplies.iter().find(|supply| supply.name == "VDD").unwrap();
        let range = vdd.range.unwrap();
        let limits = [range.minimum, range.maximum].map(|volts| volts.unwrap().to_string());
        assert_eq!(limits, ["2.95 V", "5.5 V"], "{name}");
    }
}

/// VIL, at most 0.3 VDD, and VIH, at least 0.7 VDD, of the I/O static
/// characteristics, DS6120 rev 15 and DS7147 rev 10 table 38 and DS5855 rev 16
/// and DS5839 rev 13 table 37, from the lowest VDD of the standard operating
/// voltage. NRST's, in table 42 or 41, are the same, so it has none of its own.
#[test]
fn the_pads_read_low_up_to_0_3_vdd_and_high_from_0_7_vdd() {
    let others = [("STM8S105", stm8s105().unwrap()), ("STM8S207", stm8s207().unwrap())];
    for (name, chip) in chips().into_iter().chain(others) {
        let thresholds: Vec<_> = chip
            .thresholds
            .iter()
            .map(|given| (given.vcc, given.low.of_vcc, given.low.volts, given.high.of_vcc))
            .collect();
        assert_eq!(thresholds, [(2.95, 0.3, 0.0, 0.7)], "{name}");
        assert!(chip.thresholds.iter().all(|given| given.checked && given.high.volts == 0.0));
        assert!(chip.signal_thresholds.is_empty(), "{name}");
    }
}

#[test]
fn the_supply_pins_of_the_20_pin_packages_are_those_of_table_6() {
    for (datasheet, chip) in chips() {
        let names: Vec<_> = chip.supplies.iter().map(|supply| &supply.name[..]).collect();
        assert_eq!(names, ["VCAP", "VDD", "VSS"], "{datasheet}");
        assert!(chip.supplies.iter().all(|supply| supply.checked), "{datasheet}");
        for package in &chip.packages {
            let pins: &[_] = match &package.name[..] {
                "UFQFPN20" => &[(4, "VSS"), (5, "VCAP"), (6, "VDD")],
                _ => &[(7, "VSS"), (8, "VCAP"), (9, "VDD")],
            };
            let name = &package.name;
            assert_eq!(supplies(&chip, name), supply_pins(pins), "{datasheet} {name}");
            assert_eq!(package.count, 20, "{datasheet} {name}");
            assert!(package.unconnected.is_empty(), "{datasheet} {name}");
        }
    }
    let names = |chip: &Chip| -> Vec<String> {
        chip.packages.iter().map(|package| package.name.clone()).collect()
    };
    assert_eq!(names(&stm8s103().unwrap()), ["SO20", "TSSOP20", "UFQFPN20"]);
    assert_eq!(names(&stm8s003().unwrap()), ["TSSOP20", "UFQFPN20"]);
}

// DS6120 rev 15 tables 6 and 14, and DS7147 rev 10 tables 6 and 15: PC3
// carries TIM1_CH3, and TLI and TIM1_CH1N with AFR3 and AFR7, and has an
// external interrupt. PC5 carries TIM2_CH1 with AFR0, and PD2 TIM2_CH3 with
// AFR1, which PA3 carries by default.
#[test]
fn a_pad_carries_its_remapped_functions_under_their_option_bit() {
    for (_, chip) in chips() {
        let pad = chip.pad("PC3").unwrap();
        assert_eq!(
            functions(&chip, "PC3"),
            ["EXTI.TLI [AFR3]", "TIM1.CH1N [AFR7]", "TIM1.CH3", "EXTI.PC"]
        );
        assert_eq!(functions(&chip, "PC5"), ["TIM2.CH1 [AFR0]", "SPI.SCK", "EXTI.PC"]);
        assert_eq!(functions(&chip, "PD2"), ["TIM2.CH3 [AFR1]", "ADC1.AIN3", "EXTI.PD"]);
        assert_eq!(functions(&chip, "PA3"), ["SPI.NSS [AFR1]", "TIM2.CH3", "EXTI.PA"]);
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

// ---- the STM8S105 ----

/// The names of the peripherals that `pad` carries, with their signals.
/// What `pad` carries, those that an AFR bit of OPT2 moves there first,
/// with the bit, as `"TLI [AFR3]"`.
fn functions(chip: &Chip, pad: &str) -> Vec<String> {
    let pad = chip.pad(pad).unwrap();
    let functions = pad.functions.iter();
    functions
        .map(|f| {
            let afr = f.af.map(|bit| format!(" [AFR{bit}]")).unwrap_or_default();
            format!("{}.{}{afr}", f.peripheral.as_ref().unwrap(), f.signal)
        })
        .collect()
}

/// The pads of `package`, by pin.
fn pins<'a>(chip: &'a Chip, package: &str) -> &'a [(String, Vec<String>)] {
    &chip.packages.iter().find(|candidate| candidate.name == package).unwrap().pins
}

/// What the models use is checked on the STM8S105 too.
#[test]
fn what_the_models_use_on_the_stm8s105_is_checked() {
    let chip = stm8s105().unwrap();
    let unchecked = chip.unchecked();
    let modelled = ["PA", "PB", "PC", "PD", "PE", "PF", "PG", "PH", "PI", "EXTI", "CLK", "CFG"];
    for modelled in modelled.into_iter().chain(["ITC", "TIM4"]) {
        let peripheral = format!("peripheral {modelled}");
        let registers = format!("register {modelled}.");
        assert!(
            !unchecked.iter().any(|line| *line == peripheral || line.starts_with(&registers)),
            "{modelled} is unchecked"
        );
    }
    assert!(unchecked.iter().all(|line| line.starts_with("peripheral ")), "{unchecked:?}");
}

// DS5855 rev 16 table 6 and figure 7: 2 Kbytes of RAM, 1 Kbyte of data EEPROM,
// the option bytes from 0x4800 to 0x487F and the boot ROM from 0x6000 to
// 0x67FF. Table 14: the unique ID from 0x48CD to 0x48D8.
#[test]
fn the_stm8s105s_memories_are_where_ds5855_puts_them() {
    let chip = stm8s105().unwrap();
    let memories: Vec<_> = chip
        .memories
        .iter()
        .map(|memory| (memory.name.as_str(), memory.start, memory.size))
        .collect();
    assert_eq!(
        memories,
        [
            ("boot", 0x6000, Some(0x800)),
            ("eeprom", 0x4000, Some(1024)),
            ("flash", 0x8000, None),
            ("option", 0x4800, Some(0x80)),
            ("ram", 0x0000, Some(0x800)),
            ("uid", 0x48CD, Some(12)),
        ]
    );
}

// DS5855 rev 16 section 6.1: "The top of the stack is at the RAM end address".
//
// Not settled: table 9 gives SPH 0x03 and SPL 0xFF after reset, the
// STM8S103's values, which would put the stack in the middle of the 2 Kbytes
// of RAM. RM0016 rev 14 section 3.1.2 has the stack pointer initialised to
// the RAM end address, and PM0044 rev 3 section 3 to its upper limit.
#[test]
fn the_stm8s105s_stack_pointer_starts_at_the_end_of_ram() {
    let chip = stm8s105().unwrap();
    assert_eq!(chip.core, Core::Stm8(Stm8Core { sp_reset: 0x07FF, checked: true }));
    assert_eq!(at(&chip, 0x7F08).1.reset, defined(0x07));
    assert_eq!(at(&chip, 0x7F09).1.reset, defined(0xFF));
}

// DS5855 rev 16 figure 61: the letter after 105 gives the pins, C for 48, S for
// 44 and K for 32, the digit the program memory, 4 for 16 Kbytes and 6 for 32
// Kbytes, and the letter after it the package, B for SDIP, T for LQFP and U
// for UFQFPN.
#[test]
fn an_stm8s105s_name_gives_its_pins_memory_and_package() {
    let chip = stm8s105().unwrap();
    for part in &chip.parts {
        let name = part.name.as_bytes();
        let flash = match name[9] {
            b'4' => 0x4000,
            b'6' => 0x8000,
            _ => panic!("{}", part.name),
        };
        let package = match (name[8], name[10]) {
            (b'C', b'T') => "LQFP48",
            (b'S', b'T') => "LQFP44",
            (b'K', b'T') => "LQFP32",
            (b'K', b'U') => "UFQFPN32",
            (b'K', b'B') => "SDIP32",
            _ => panic!("{}", part.name),
        };
        assert_eq!(
            (part.memory["flash"], part.package.as_str()),
            (flash, package),
            "{}",
            part.name
        );
    }
    assert_eq!(chip.parts.len(), 10);
}

// DS5855 rev 16 table 7: nine ports of five registers each from 0x5000.
#[test]
fn the_stm8s105s_ports_run_from_pa_to_pi() {
    let chip = stm8s105().unwrap();
    for (index, port) in
        ["PA", "PB", "PC", "PD", "PE", "PF", "PG", "PH", "PI"].into_iter().enumerate()
    {
        for (offset, name) in ["ODR", "IDR", "DDR", "CR1", "CR2"].into_iter().enumerate() {
            let (peripheral, register) = at(&chip, 0x5000 + 5 * index as u32 + offset as u32);
            assert_eq!((peripheral, register.name.as_str()), (port, name));
        }
    }
    assert_eq!(at(&chip, 0x5012).1.reset, defined(0x02));
}

// DS5855 rev 16 table 8: TIM2 and TIM4 without the two reserved bytes after
// CR1, TIM3 at 0x5320 and UART2 at 0x5240.
#[test]
fn the_stm8s105s_timers_and_uart_are_where_table_8_puts_them() {
    let chip = stm8s105().unwrap();
    let expected = [
        (0x5240, "UART2", "SR", 0xC0),
        (0x5249, "UART2", "CR6", 0x00),
        (0x524B, "UART2", "PSCR", 0x00),
        (0x5300, "TIM2", "CR1", 0x00),
        (0x5301, "TIM2", "IER", 0x00),
        (0x530D, "TIM2", "ARRH", 0xFF),
        (0x5314, "TIM2", "CCR3L", 0x00),
        (0x5320, "TIM3", "CR1", 0x00),
        (0x5327, "TIM3", "CCER1", 0x00),
        (0x532B, "TIM3", "ARRH", 0xFF),
        (0x5330, "TIM3", "CCR2L", 0x00),
        (0x5340, "TIM4", "CR1", 0x00),
        (0x5341, "TIM4", "IER", 0x00),
        (0x5346, "TIM4", "ARR", 0xFF),
    ];
    for (address, name, register, reset) in expected {
        let (peripheral, found) = at(&chip, address);
        assert_eq!((peripheral, found.name.as_str()), (name, register), "{address:#06X}");
        assert_eq!(found.reset, defined(reset), "{address:#06X}");
    }
    assert_eq!(at(&chip, 0x5241).1.reset.defined, 0x00);
    let tim2 = chip.peripheral("TIM2").unwrap();
    assert_eq!(tim2.registers.last().unwrap().address, 0x5314);
    let tim4 = chip.peripheral("TIM4").unwrap();
    assert_eq!(tim4.registers.last().unwrap().address, 0x5346);
}

// DS5855 rev 16 table 10: the IRQ numbers.
#[test]
fn the_stm8s105s_interrupts_are_numbered_as_table_10_has_them() {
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
        ("TIM3", "update", 15),
        ("TIM3", "capture_compare", 16),
        ("I2C", "global", 19),
        ("UART2", "tx", 20),
        ("UART2", "rx", 21),
        ("ADC1", "global", 22),
        ("TIM4", "update", 23),
        ("FLASH", "global", 24),
    ];
    let chip = stm8s105().unwrap();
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

// DS5855 rev 16 table 2: the peripheral clock gates. TIM3 has PCKEN16, and
// UART2 PCKEN13, which is UART1's on the STM8S103.
#[test]
fn each_stm8s105_gate_is_the_bit_table_2_gives() {
    let expected = [
        ("TIM1", "PCKENR1", 7),
        ("TIM3", "PCKENR1", 6),
        ("TIM2", "PCKENR1", 5),
        ("TIM4", "PCKENR1", 4),
        ("UART2", "PCKENR1", 3),
        ("SPI", "PCKENR1", 1),
        ("I2C", "PCKENR1", 0),
        ("ADC1", "PCKENR2", 3),
        ("AWU", "PCKENR2", 2),
    ];
    let chip = stm8s105().unwrap();
    for (name, register, bit) in expected {
        let gate = chip.peripheral(name).unwrap().gate.as_ref().unwrap();
        assert_eq!((gate.peripheral.as_str(), gate.register.as_str()), ("CLK", register));
        assert_eq!(gate.bit, bit, "{name}");
        assert!(gate.on_when_set && gate.on_at_reset, "{name}");
    }
}

// DS5855 rev 16 table 1: 38 ports in the 48-pin package, 34 in the 44-pin and
// 25 in the 32-pin ones. Table 5 and figures 3 to 6: the pins.
#[test]
fn the_stm8s105s_packages_carry_the_ports_table_1_counts() {
    let chip = stm8s105().unwrap();
    for (package, ports) in
        [("LQFP48", 38), ("LQFP44", 34), ("LQFP32", 25), ("UFQFPN32", 25), ("SDIP32", 25)]
    {
        let pins = pins(&chip, package);
        assert_eq!(pins.len(), ports + 1, "{package}");
        assert!(pins.iter().any(|(_, pads)| pads == &["NRST"]), "{package}");
    }
    assert_eq!(pins(&chip, "LQFP32"), pins(&chip, "UFQFPN32"));
    let pin = |package, pin: u32| {
        let package = chip.packages.iter().find(|candidate| candidate.name == package).unwrap();
        package.pin(&pin.to_string()).map(|pads| pads[0].clone())
    };
    assert_eq!(pin("LQFP48", 9).as_deref(), Some("PA3"));
    assert_eq!(pin("LQFP48", 48).as_deref(), Some("PD7"));
    assert_eq!(pin("LQFP44", 9).as_deref(), Some("PA4"));
    assert_eq!(pin("LQFP44", 27).as_deref(), Some("PC5"));
    assert_eq!(pin("LQFP32", 8).as_deref(), Some("PF4"));
    assert_eq!(pin("SDIP32", 1).as_deref(), Some("PD3"));
    assert_eq!(pin("SDIP32", 32).as_deref(), Some("PD2"));
}

// DS5855 rev 16 table 5: the supply pins, by package. The 32-pin packages
// have one I/O supply, without a ground of its own, which the table names
// VDDIO_1 and figures 5 and 6 VDDIO. No pin is unconnected.
#[test]
fn the_stm8s105s_supply_pins_are_those_of_table_5() {
    let chip = stm8s105().unwrap();
    let head = [(4, "VSSIO_1"), (5, "VSS"), (6, "VCAP"), (7, "VDD"), (8, "VDDIO_1")];
    let with = |rest: [(u32, &'static str); 4]| supply_pins(&[&head[..], &rest[..]].concat());
    let lqfp48 = with([(13, "VDDA"), (14, "VSSA"), (31, "VSSIO_2"), (32, "VDDIO_2")]);
    let lqfp44 = with([(12, "VDDA"), (13, "VSSA"), (28, "VSSIO_2"), (29, "VDDIO_2")]);
    let lqfp32 = supply_pins(&[
        (4, "VSS"),
        (5, "VCAP"),
        (6, "VDD"),
        (7, "VDDIO_1"),
        (9, "VDDA"),
        (10, "VSSA"),
    ]);
    let sdip32 = supply_pins(&[
        (9, "VSS"),
        (10, "VCAP"),
        (11, "VDD"),
        (12, "VDDIO_1"),
        (14, "VDDA"),
        (15, "VSSA"),
    ]);
    assert_eq!(supplies(&chip, "LQFP48"), lqfp48);
    assert_eq!(supplies(&chip, "LQFP44"), lqfp44);
    assert_eq!(supplies(&chip, "LQFP32"), lqfp32);
    assert_eq!(supplies(&chip, "UFQFPN32"), lqfp32);
    assert_eq!(supplies(&chip, "SDIP32"), sdip32);
    let mut counts = counts(&chip);
    counts.sort();
    let none: &[String] = &[];
    assert_eq!(
        counts,
        [
            ("LQFP32", 32, none),
            ("LQFP44", 44, none),
            ("LQFP48", 48, none),
            ("SDIP32", 32, none),
            ("UFQFPN32", 32, none),
        ]
    );
    let names: Vec<_> = chip.supplies.iter().map(|supply| &supply.name[..]).collect();
    assert_eq!(
        names,
        ["VCAP", "VDD", "VDDA", "VDDIO_1", "VDDIO_2", "VSS", "VSSA", "VSSIO_1", "VSSIO_2"]
    );
    assert!(chip.supplies.iter().all(|supply| supply.checked));
}

// DS5855 rev 16 tables 5 and 13: UART2 on PD5 and PD6, its clock on PC1, and
// the remapped functions next to the default ones, such as PD0's TIM1_BKIN
// with AFR3 and CLK_CCO with AFR2. PE1 and PE2 are true open drain, "T" in
// table 5.
#[test]
fn the_stm8s105s_pads_carry_the_functions_of_table_5() {
    let chip = stm8s105().unwrap();
    assert_eq!(functions(&chip, "PD5"), ["UART2.TX", "EXTI.PD"]);
    assert_eq!(functions(&chip, "PD6"), ["UART2.RX", "EXTI.PD"]);
    assert_eq!(functions(&chip, "PC1"), ["TIM1.CH1", "UART2.CK", "EXTI.PC"]);
    assert_eq!(
        functions(&chip, "PD0"),
        ["CLK.CCO [AFR2]", "TIM1.BKIN [AFR3]", "TIM3.CH2", "EXTI.PD"]
    );
    assert_eq!(functions(&chip, "PD7"), ["TIM1.CH4 [AFR4]", "EXTI.TLI", "EXTI.PD"]);
    assert_eq!(functions(&chip, "PA3"), ["TIM3.CH1 [AFR1]", "TIM2.CH3", "EXTI.PA"]);
    assert_eq!(functions(&chip, "PD2"), ["TIM2.CH3 [AFR1]", "TIM3.CH1", "EXTI.PD"]);
    assert_eq!(functions(&chip, "PF4"), ["ADC1.AIN12"]);
    let open_drain: Vec<_> =
        chip.pads.iter().filter(|pad| pad.open_drain).map(|pad| &pad.name[..]).collect();
    assert_eq!(open_drain, ["PE1", "PE2"]);
}

// DS5855 rev 16 table 1: 35, 31 and 23 external interrupt pins in the 48-,
// 44- and 32-pin packages. Every pad of a port has one, but PA1, PF4, PG0 and
// PG1, table 5.
//
// Not settled: table 5 gives PA2 none either, which makes one fewer in each
// package than table 1 counts. RM0016 rev 14 section 6.6 has them on PA[6:2],
// and DS5839 rev 13 table 6 gives the STM8S207's PA2 one.
#[test]
fn the_stm8s105s_pads_with_an_external_interrupt_are_those_table_1_counts() {
    let chip = stm8s105().unwrap();
    let without: Vec<_> = chip
        .pads
        .iter()
        .filter(|pad| pad.port.is_some())
        .filter(|pad| !pad.functions.iter().any(|function| function.signal == pad.name[..2]))
        .map(|pad| &pad.name[..])
        .collect();
    assert_eq!(without, ["PA1", "PF4", "PG0", "PG1"]);
    for (package, count) in [("LQFP48", 35), ("LQFP44", 31), ("LQFP32", 23)] {
        let with = pins(&chip, package)
            .iter()
            .filter(|(_, pads)| pads[0] != "NRST" && !without.contains(&&pads[0][..]))
            .count();
        assert_eq!(with, count, "{package}");
    }
}

// ---- the STM8S207 ----

/// What the models use is checked on the STM8S207 too.
#[test]
fn what_the_models_use_on_the_stm8s207_is_checked() {
    let chip = stm8s207().unwrap();
    let unchecked = chip.unchecked();
    let modelled = ["PA", "PB", "PC", "PD", "PE", "PF", "PG", "PH", "PI", "EXTI", "CLK", "CFG"];
    for modelled in modelled.into_iter().chain(["ITC", "TIM4", "UART1"]) {
        let peripheral = format!("peripheral {modelled}");
        let registers = format!("register {modelled}.");
        assert!(
            !unchecked.iter().any(|line| *line == peripheral || line.starts_with(&registers)),
            "{modelled} is unchecked"
        );
    }
    assert!(unchecked.iter().all(|line| line.starts_with("peripheral ")), "{unchecked:?}");
}

// DS5839 rev 13 figure 8 and table 7: 6 Kbytes of RAM, the option bytes from
// 0x4800 to 0x487F and the boot ROM from 0x6000 to 0x67FF. Table 14: the
// unique ID from 0x48CD to 0x48D8. Table 10: SPH 0x17 and SPL 0xFF.
#[test]
fn the_stm8s207s_memories_are_where_ds5839_puts_them() {
    let chip = stm8s207().unwrap();
    let memories: Vec<_> = chip
        .memories
        .iter()
        .map(|memory| (memory.name.as_str(), memory.start, memory.size))
        .collect();
    assert_eq!(
        memories,
        [
            ("boot", 0x6000, Some(0x800)),
            ("eeprom", 0x4000, None),
            ("flash", 0x8000, None),
            ("option", 0x4800, Some(0x80)),
            ("ram", 0x0000, Some(0x1800)),
            ("uid", 0x48CD, Some(12)),
        ]
    );
    assert_eq!(chip.core, Core::Stm8(Stm8Core { sp_reset: 0x17FF, checked: true }));
    assert_eq!(at(&chip, 0x7F08).1.reset, defined(0x17));
}

// DS5839 rev 13 table 2: each part's program memory and data EEPROM, which
// does not follow the program memory, and figure 59: the letter after 207
// gives the pins, M for 80, R for 64, C for 48, S for 44 and K for 32, the
// one after it the program memory, and T the LQFP.
#[test]
fn each_stm8s207_part_has_the_memory_of_table_2() {
    let expected = [
        ("STM8S207MBT", "LQFP80", 128, 2048),
        ("STM8S207M8T", "LQFP80", 64, 2048),
        ("STM8S207RBT", "LQFP64", 128, 2048),
        ("STM8S207R8T", "LQFP64", 64, 1536),
        ("STM8S207R6T", "LQFP64", 32, 1024),
        ("STM8S207CBT", "LQFP48", 128, 2048),
        ("STM8S207C8T", "LQFP48", 64, 1536),
        ("STM8S207C6T", "LQFP48", 32, 1024),
        ("STM8S207SBT", "LQFP44", 128, 1536),
        ("STM8S207S8T", "LQFP44", 64, 1536),
        ("STM8S207S6T", "LQFP44", 32, 1024),
        ("STM8S207K8T", "LQFP32", 64, 1024),
        ("STM8S207K6T", "LQFP32", 32, 1024),
    ];
    let chip = stm8s207().unwrap();
    let parts: Vec<_> = chip
        .parts
        .iter()
        .map(|part| {
            let flash = part.memory["flash"] / 1024;
            (part.name.as_str(), part.package.as_str(), flash, part.memory["eeprom"])
        })
        .collect();
    let mut expected = expected.to_vec();
    expected.sort();
    assert_eq!(parts, expected);
}

// DS5839 rev 13 table 11: the IRQ numbers, without the STM8S208's beCAN at 8
// and 9.
#[test]
fn the_stm8s207s_interrupts_are_numbered_as_table_11_has_them() {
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
        ("TIM3", "update", 15),
        ("TIM3", "capture_compare", 16),
        ("UART1", "tx", 17),
        ("UART1", "rx", 18),
        ("I2C", "global", 19),
        ("UART3", "tx", 20),
        ("UART3", "rx", 21),
        ("ADC2", "global", 22),
        ("TIM4", "update", 23),
        ("FLASH", "global", 24),
    ];
    let chip = stm8s207().unwrap();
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

// DS5839 rev 13 table 3: the peripheral clock gates. UART1 has PCKEN12 and
// UART3 PCKEN13.
#[test]
fn each_stm8s207_gate_is_the_bit_table_3_gives() {
    let expected = [
        ("TIM1", "PCKENR1", 7),
        ("TIM3", "PCKENR1", 6),
        ("TIM2", "PCKENR1", 5),
        ("TIM4", "PCKENR1", 4),
        ("UART3", "PCKENR1", 3),
        ("UART1", "PCKENR1", 2),
        ("SPI", "PCKENR1", 1),
        ("I2C", "PCKENR1", 0),
        ("ADC2", "PCKENR2", 3),
        ("AWU", "PCKENR2", 2),
    ];
    let chip = stm8s207().unwrap();
    for (name, register, bit) in expected {
        let gate = chip.peripheral(name).unwrap().gate.as_ref().unwrap();
        assert_eq!((gate.peripheral.as_str(), gate.register.as_str()), ("CLK", register));
        assert_eq!(gate.bit, bit, "{name}");
        assert!(gate.on_when_set && gate.on_at_reset, "{name}");
    }
}

// DS5839 rev 13 table 9: UART3 without CR5, GTR and PSCR, ADC2 at 0x5400, I2C
// without PECR, removed in rev 11 (table 58), and no CLK_CANCCR, which is the
// STM8S208's.
#[test]
fn the_stm8s207s_registers_are_where_table_9_puts_them() {
    let chip = stm8s207().unwrap();
    let expected = [
        (0x5230, "UART1", "SR", 0xC0),
        (0x523A, "UART1", "PSCR", 0x00),
        (0x5240, "UART3", "SR", 0xC0),
        (0x5247, "UART3", "CR4", 0x00),
        (0x5249, "UART3", "CR6", 0x00),
        (0x5219, "I2C", "SR3", 0x00),
        (0x521D, "I2C", "TRISER", 0x02),
        (0x5301, "TIM2", "IER", 0x00),
        (0x5341, "TIM4", "IER", 0x00),
        (0x5400, "ADC2", "CSR", 0x00),
        (0x5406, "ADC2", "TDRH", 0x00),
        (0x5407, "ADC2", "TDRL", 0x00),
    ];
    for (address, name, register, reset) in expected {
        let (peripheral, found) = at(&chip, address);
        assert_eq!((peripheral, found.name.as_str()), (name, register), "{address:#06X}");
        assert_eq!(found.reset, defined(reset), "{address:#06X}");
    }
    assert_eq!(at(&chip, 0x5404).1.reset.defined, 0x00);
    let registers = chip.peripherals.iter().flat_map(|peripheral| &peripheral.registers);
    let addresses: Vec<_> = registers.map(|register| register.address).collect();
    for address in [0x5248, 0x524A, 0x521E, 0x50CB] {
        assert!(!addresses.contains(&address), "{address:#06X}");
    }
}

// DS5839 rev 13 table 2: 68 ports in the 80-pin package, 52 in the 64-pin, 38
// in the 48-pin, 34 in the 44-pin and 25 in the 32-pin. Table 6 and figures 3
// to 7: the pins.
#[test]
fn the_stm8s207s_packages_carry_the_ports_table_2_counts() {
    let chip = stm8s207().unwrap();
    for (package, ports) in
        [("LQFP80", 68), ("LQFP64", 52), ("LQFP48", 38), ("LQFP44", 34), ("LQFP32", 25)]
    {
        let pins = pins(&chip, package);
        assert_eq!(pins.len(), ports + 1, "{package}");
        assert!(pins.iter().any(|(_, pads)| pads == &["NRST"]), "{package}");
    }
    let pin = |package, pin: u32| {
        let package = chip.packages.iter().find(|candidate| candidate.name == package).unwrap();
        package.pin(&pin.to_string()).map(|pads| pads[0].clone())
    };
    assert_eq!(pin("LQFP80", 13).as_deref(), Some("PH0"));
    assert_eq!(pin("LQFP80", 72).as_deref(), Some("PI7"));
    assert_eq!(pin("LQFP64", 48).as_deref(), Some("PI0"));
    assert_eq!(pin("LQFP64", 52).as_deref(), Some("PE4"));
    assert_eq!(pin("LQFP48", 37).as_deref(), Some("PE3"));
    assert_eq!(pin("LQFP44", 27).as_deref(), Some("PC5"));
    assert_eq!(pin("LQFP32", 8).as_deref(), Some("PF4"));
    assert_eq!(pin("LQFP32", 32).as_deref(), Some("PD7"));
}

// DS5839 rev 13 table 6: UART1 on PA4 to PA6 and UART3 on PD5 and PD6, the
// STM8S208's CAN_TX and CAN_RX left off PG0 and PG1, TIM1's complementary
// outputs on port H, and PE1 and PE2 true open drain.
#[test]
fn the_stm8s207s_pads_carry_the_functions_of_table_6() {
    let chip = stm8s207().unwrap();
    assert_eq!(functions(&chip, "PA4"), ["UART1.RX", "EXTI.PA"]);
    assert_eq!(functions(&chip, "PA5"), ["UART1.TX", "EXTI.PA"]);
    assert_eq!(functions(&chip, "PA6"), ["UART1.CK", "EXTI.PA"]);
    assert_eq!(functions(&chip, "PD5"), ["UART3.TX", "EXTI.PD"]);
    assert_eq!(functions(&chip, "PD6"), ["UART3.RX", "EXTI.PD"]);
    assert_eq!(functions(&chip, "PC0"), ["ADC2.ETR", "EXTI.PC"]);
    assert_eq!(functions(&chip, "PF7"), ["ADC2.AIN15"]);
    assert_eq!(functions(&chip, "PH7"), ["TIM1.CH1N"]);
    assert!(functions(&chip, "PG0").is_empty());
    assert!(functions(&chip, "PG1").is_empty());
    let open_drain: Vec<_> =
        chip.pads.iter().filter(|pad| pad.open_drain).map(|pad| &pad.name[..]).collect();
    assert_eq!(open_drain, ["PE1", "PE2"]);
}

// DS5839 rev 13 table 6: the supply pins, by package. The 80-pin and 64-pin
// packages have the ADC's references, VREF+ and VREF-, on pins of their own.
// The 32-pin package has one I/O supply, without a ground of its own, which
// the table names VDDIO_1 and figure 7 VDDIO. No pin is unconnected.
#[test]
fn the_stm8s207s_supply_pins_are_those_of_table_6() {
    let chip = stm8s207().unwrap();
    let head = [(4, "VSSIO_1"), (5, "VSS"), (6, "VCAP"), (7, "VDD"), (8, "VDDIO_1")];
    let with = |rest: &[(u32, &'static str)]| supply_pins(&[&head[..], rest].concat());
    let lqfp80 = with(&[
        (22, "VREF+"),
        (23, "VDDA"),
        (24, "VSSA"),
        (25, "VREF-"),
        (48, "VSSIO_2"),
        (49, "VDDIO_2"),
    ]);
    let lqfp64 = with(&[
        (18, "VREF+"),
        (19, "VDDA"),
        (20, "VSSA"),
        (21, "VREF-"),
        (39, "VSSIO_2"),
        (40, "VDDIO_2"),
    ]);
    let lqfp48 = with(&[(13, "VDDA"), (14, "VSSA"), (31, "VSSIO_2"), (32, "VDDIO_2")]);
    let lqfp44 = with(&[(12, "VDDA"), (13, "VSSA"), (28, "VSSIO_2"), (29, "VDDIO_2")]);
    let lqfp32 = supply_pins(&[
        (4, "VSS"),
        (5, "VCAP"),
        (6, "VDD"),
        (7, "VDDIO_1"),
        (9, "VDDA"),
        (10, "VSSA"),
    ]);
    assert_eq!(supplies(&chip, "LQFP80"), lqfp80);
    assert_eq!(supplies(&chip, "LQFP64"), lqfp64);
    assert_eq!(supplies(&chip, "LQFP48"), lqfp48);
    assert_eq!(supplies(&chip, "LQFP44"), lqfp44);
    assert_eq!(supplies(&chip, "LQFP32"), lqfp32);
    let mut counts = counts(&chip);
    counts.sort();
    let none: &[String] = &[];
    assert_eq!(
        counts,
        [
            ("LQFP32", 32, none),
            ("LQFP44", 44, none),
            ("LQFP48", 48, none),
            ("LQFP64", 64, none),
            ("LQFP80", 80, none),
        ]
    );
    let names: Vec<_> = chip.supplies.iter().map(|supply| &supply.name[..]).collect();
    assert_eq!(
        names,
        [
            "VCAP", "VDD", "VDDA", "VDDIO_1", "VDDIO_2", "VREF+", "VREF-", "VSS", "VSSA",
            "VSSIO_1", "VSSIO_2"
        ]
    );
    assert!(chip.supplies.iter().all(|supply| supply.checked));
}

// DS5839 rev 13 table 6: ports A to E have external interrupts, but for PA1,
// and table 2 counts 37, 36, 35, 31 and 23 of them by package. RM0016 rev 14
// section 6.6 has them on PA[6:2] too.
#[test]
fn the_stm8s207s_pads_with_an_external_interrupt_are_those_table_2_counts() {
    let chip = stm8s207().unwrap();
    let with: Vec<_> = chip
        .pads
        .iter()
        .filter(|pad| pad.functions.iter().any(|function| function.signal == pad.name[..2]))
        .map(|pad| &pad.name[..])
        .collect();
    assert!(!with.contains(&"PA1") && with.contains(&"PA2"));
    assert!(with.iter().all(|pad| ["PA", "PB", "PC", "PD", "PE"].contains(&&pad[..2])));
    for (package, count) in
        [("LQFP80", 37), ("LQFP64", 36), ("LQFP48", 35), ("LQFP44", 31), ("LQFP32", 23)]
    {
        let pins = pins(&chip, package).iter();
        let pins = pins.filter(|(_, pads)| with.contains(&&pads[0][..])).count();
        assert_eq!(pins, count, "{package}");
    }
}

/// The option bytes of `chip`: each one's name, offset from 0x4800 and
/// factory default.
fn option_bytes(chip: &Chip) -> Vec<(&str, u32, u32)> {
    let mut options: Vec<_> =
        chip.fuses.iter().map(|fuse| (fuse.name.as_str(), fuse.address, fuse.shipped)).collect();
    options.sort_by_key(|&(_, address, _)| address);
    options
}

/// The option bytes of OPT0 to NOPT5, which every STM8S has.
const OPT0_TO_NOPT5: [(&str, u32, u32); 11] = [
    ("OPT0", 0, 0x00),
    ("OPT1", 1, 0x00),
    ("NOPT1", 2, 0xFF),
    ("OPT2", 3, 0x00),
    ("NOPT2", 4, 0xFF),
    ("OPT3", 5, 0x00),
    ("NOPT3", 6, 0xFF),
    ("OPT4", 7, 0x00),
    ("NOPT4", 8, 0xFF),
    ("OPT5", 9, 0x00),
    ("NOPT5", 10, 0xFF),
];

// DS6120 rev 15 table 11 and DS7147 rev 10 table 12: the option bytes from
// 0x4800 to 0x480A, OPT0 to NOPT5, with their factory defaults. DS5855 rev 16
// table 11 and DS5839 rev 13 table 12 add OPT6 and OPT7 with their
// complements, and OPTBL and NOPTBL at 0x487E and 0x487F.
#[test]
fn the_option_bytes_are_where_the_datasheets_put_them() {
    for chip in [stm8s103().unwrap(), stm8s003().unwrap()] {
        assert_eq!(option_bytes(&chip), OPT0_TO_NOPT5, "{}", chip.name);
    }
    let more = [
        ("OPT6", 11, 0x00),
        ("NOPT6", 12, 0xFF),
        ("OPT7", 13, 0x00),
        ("NOPT7", 14, 0xFF),
        ("OPTBL", 0x7E, 0x00),
        ("NOPTBL", 0x7F, 0xFF),
    ];
    let expected: Vec<_> = OPT0_TO_NOPT5.iter().chain(&more).copied().collect();
    for chip in [stm8s105().unwrap(), stm8s207().unwrap()] {
        assert_eq!(option_bytes(&chip), expected, "{}", chip.name);
    }
}

// DS5839 rev 13 table 12: the STM8S207's OPT3 has no HSITRIM, which the
// others' have at bit 4 (DS6120 rev 15 table 11), and its OPT7 has the flash
// wait state at bit 0.
#[test]
fn the_stm8s207s_option_bytes_have_its_own_fields() {
    let fields = |chip: &Chip, name: &str| -> Vec<(String, u32)> {
        let fuse = chip.fuse(name).unwrap();
        fuse.fields.iter().map(|field| (field.name.clone(), field.bit)).collect()
    };
    let s207 = stm8s207().unwrap();
    assert!(!fields(&s207, "OPT3").iter().any(|(name, _)| name == "HSITRIM"));
    assert_eq!(fields(&s207, "OPT7"), [("WAITSTATE".to_owned(), 0)]);
    let s103 = stm8s103().unwrap();
    assert!(fields(&s103, "OPT3").contains(&("HSITRIM".to_owned(), 4)));
}
