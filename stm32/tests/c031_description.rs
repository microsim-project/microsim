//! The STM32C031's description against ST's SVD of it, the witness. Every
//! difference is a mistake in one of the two, and is listed here with the
//! section of RM0490 rev 6 or DS13867 rev 4 that decides which.

use std::path::Path;

use microsim_chipdesc::{Chip, Reset};

/// The C031's description, as the crate's files give it.
fn description() -> Chip {
    let directory = Path::new(env!("CARGO_MANIFEST_DIR")).join("chips/c0");
    let read = |name: &str| std::fs::read_to_string(directory.join(name)).unwrap();
    let mut kinds = Vec::new();
    for entry in std::fs::read_dir(&directory).unwrap() {
        let name = entry.unwrap().file_name().into_string().unwrap();
        if name != "family.toml" && name != "stm32c031.toml" {
            let kind = name.strip_suffix(".toml").unwrap().to_owned();
            kinds.push((kind, read(&name)));
        }
    }
    kinds.sort();
    let kinds: Vec<(&str, &str)> = kinds.iter().map(|(n, t)| (&n[..], &t[..])).collect();
    microsim_chipdesc::load(&read("family.toml"), &kinds, &read("stm32c031.toml"))
        .unwrap_or_else(|error| panic!("{error}"))
}

/// ST's SVD of the C031. Panics, saying how to fetch it, if the submodule is
/// missing: a test that skips would pass without checking anything.
fn svd() -> microsim_svd::Device {
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../resources/stm/stm32c0/svd/STM32C031.svd");
    let xml = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
            path.display()
        )
    });
    microsim_svd::parse(&xml).unwrap()
}

/// The SVD's name for a peripheral, where it differs from RM0490's.
fn svd_name(name: &str) -> &str {
    match name {
        "DMA1" => "DMA",
        "I2C1" => "I2C",
        name => name,
    }
}

fn show(reset: Reset) -> String {
    format!("{:#010X}/{:#010X}", reset.value, reset.defined)
}

/// Every way the description and the SVD differ, one line each.
fn differences(chip: &Chip, svd: &microsim_svd::Device) -> Vec<String> {
    let mut differences = Vec::new();
    for theirs in &svd.peripherals {
        if !chip.peripherals.iter().any(|ours| svd_name(&ours.name) == theirs.name) {
            differences.push(format!("{}: only in the SVD", theirs.name));
        }
    }
    for ours in &chip.peripherals {
        let Some(theirs) = svd.peripherals.iter().find(|p| p.name == svd_name(&ours.name)) else {
            differences.push(format!("{}: not in the SVD", ours.name));
            continue;
        };
        let name = &ours.name;
        if ours.base != Some(theirs.base_address) {
            differences
                .push(format!("{name}: base {:X?}, SVD {:#X}", ours.base, theirs.base_address));
        }
        let size = theirs.address_blocks.iter().map(|b| b.offset + b.size).max();
        if ours.size != size {
            differences.push(format!("{name}: size {:X?}, SVD {size:X?}", ours.size));
        }
        let mut our_interrupts: Vec<_> = ours.interrupts.iter().map(|i| i.number).collect();
        let mut their_interrupts: Vec<_> = theirs.interrupts.iter().map(|i| i.value).collect();
        our_interrupts.sort();
        their_interrupts.sort();
        if our_interrupts != their_interrupts {
            differences
                .push(format!("{name}: interrupts {our_interrupts:?}, SVD {their_interrupts:?}"));
        }
        let their_registers: Vec<_> =
            theirs.registers.iter().filter(|r| r.alternate_register.is_none()).collect();
        for register in &ours.registers {
            let offset = register.address - theirs.base_address;
            let Some(their) = their_registers.iter().find(|r| r.offset == offset) else {
                differences.push(format!("{name}.{}: not in the SVD", register.name));
                continue;
            };
            let their_reset =
                Reset { value: their.reset_value & their.reset_mask, defined: their.reset_mask };
            let our_reset =
                Reset { value: register.reset.value & register.reset.defined, ..register.reset };
            if our_reset != their_reset {
                differences.push(format!(
                    "{name}.{}: reset {}, SVD {}",
                    register.name,
                    show(our_reset),
                    show(their_reset)
                ));
            }
            if register.size != their.size {
                differences.push(format!(
                    "{name}.{}: {} bits, SVD {}",
                    register.name, register.size, their.size
                ));
            }
        }
        for their in &their_registers {
            if !ours.registers.iter().any(|r| r.address - theirs.base_address == their.offset) {
                differences.push(format!("{name}: SVD has {} at {:#X}", their.name, their.offset));
            }
        }
    }
    differences
}

/// Where the description and the SVD differ, and why the description is
/// right.
const DIFFERENCES: &[&str] = &[
    // RM0490 table 7: 1 KB.
    "DMAMUX: size Some(400), SVD Some(800)",
    // RM0490 table 56: PVM is the VDDIO2 monitor, and the C031 has no VDDIO2,
    // DS13867 figure 1.
    "EXTI: interrupts [5, 6, 7], SVD [1, 5, 6, 7]",
    // RM0490 sections 4.7.7 to 4.7.13: the bits loaded from the option bytes.
    "FLASH.PCROP1ASR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFF00",
    "FLASH.PCROP1AER: reset 0x00000000/0x7FFFFE00, SVD 0x00000000/0x7FFFFF00",
    "FLASH.WRP1AR: reset 0x00000000/0xFF80FF80, SVD 0x00000000/0xFFC0FFC0",
    "FLASH.WRP1BR: reset 0x00000000/0xFF80FF80, SVD 0x00000000/0xFFC0FFC0",
    "FLASH.PCROP1BSR: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFF00",
    "FLASH.PCROP1BER: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0xFFFFFF00",
    "FLASH.SECR: reset 0x00000000/0xFFFEFF80, SVD 0x00000000/0xFFFEFF00",
    // RM0490 sections 8.5.1, 8.5.3 and 8.5.4: the SVD gives every port the
    // reset values of port A.
    "GPIOB.MODER: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOB.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOB.PUPDR: reset 0x00000000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOC.MODER: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOC.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOC.PUPDR: reset 0x00000000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOD.MODER: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOD.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOD.PUPDR: reset 0x00000000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    "GPIOF.MODER: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0xEBFFFFFF/0xFFFFFFFF",
    "GPIOF.OSPEEDR: reset 0x00000000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    "GPIOF.PUPDR: reset 0x00000000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    // RM0490 section 6.4.1: "Power-on reset value: 0x0000 1540".
    "RCC.CR: reset 0x00001540/0xFFFFFFFF, SVD 0x00000500/0xFFFFFFFF",
    // RM0490 sections 6.4.16 to 6.4.18.
    "RCC.IOPSMENR: reset 0x0000002F/0xFFFFFFFF, SVD 0x0000003F/0xFFFFFFFF",
    "RCC.AHBSMENR: reset 0x00001301/0xFFFFFFFF, SVD 0x00051303/0xFFFFFFFF",
    "RCC.APBSMENR1: reset 0x186F7C03/0xFFFFFFFF, SVD 0x18EF7F36/0xFFFFFFFF",
    // Not settled: RM0490 table 125 gives basic USARTs no prescaler, but not
    // whether the register is there. The description leaves it out, unchecked.
    "USART2: SVD has USART_PRESC at 0x2C",
];

#[test]
fn the_description_differs_from_the_svd_only_where_the_manual_says_so() {
    assert_eq!(differences(&description(), &svd()), DIFFERENCES);
}

/// What is unchecked, and why: the core for want of a document, the rest left
/// to hardware, or not modelled.
#[test]
fn what_is_unchecked_is_known() {
    let unchecked: Vec<_> = description()
        .unchecked()
        .into_iter()
        .filter(|entry| !entry.starts_with("register ") || modelled(entry))
        .collect();
    assert_eq!(
        unchecked,
        [
            // No document at hand gives the core's revision or VTOR.
            "core",
            // RM0490 sections 26.8.9 and 26.8.10 give two reset values.
            "register USART1.ISR",
            // RM0490 table 125 gives full USARTs a prescaler, but section
            // 26.8.14 does not say whether basic ones have the register.
            "register USART1.PRESC",
            "register USART2.ISR",
            // DS13867 table 12 gives the pins. Not written yet.
            "package LQFP32",
            "package LQFP48",
            "package TSSOP20",
            "package UFQFPN28",
            "package UFQFPN32",
            "package UFQFPN48",
        ]
    );
}

/// Whether an unchecked register belongs to a peripheral that Microsim
/// models. Others' registers only name the register in a fault.
fn modelled(entry: &str) -> bool {
    ["GPIO", "RCC.", "FLASH.", "USART"]
        .iter()
        .any(|prefix| entry["register ".len()..].starts_with(prefix))
}

/// The pads carry every route of the hand-written description, with the
/// same alternate function and direction.
#[test]
fn the_pads_carry_every_route_of_the_hand_written_description() {
    let chip = description();
    for route in microsim_stm32::c0::STM32C031.routes {
        let (peripheral, signal) = route.signal.split_once('_').unwrap();
        let direction = match route.direction {
            microsim_stm32::Direction::In => microsim_chipdesc::Direction::In,
            microsim_stm32::Direction::Out => microsim_chipdesc::Direction::Out,
        };
        let pad = chip.pad(route.pin).unwrap();
        assert!(
            pad.functions.iter().any(|function| function.af == Some(route.af)
                && function.peripheral.as_deref() == Some(peripheral)
                && function.signal == signal
                && function.direction == Some(direction)),
            "{} AF{} {}",
            route.pin,
            route.af,
            route.signal
        );
    }
}

/// DS13867 rev 4 tables 13 to 20 give 45 pads: PA0 to PA15, PB0 to PB15, PC6,
/// PC7, PC13 to PC15, PD0 to PD3 and PF0 to PF3.
#[test]
fn the_chip_has_the_pads_of_the_alternate_function_tables() {
    let chip = description();
    let mut pads: Vec<_> = (0..16).map(|bit| format!("PA{bit}")).collect();
    pads.extend((0..16).map(|bit| format!("PB{bit}")));
    pads.extend([6, 7, 13, 14, 15].map(|bit| format!("PC{bit}")));
    pads.extend((0..4).map(|bit| format!("PD{bit}")));
    pads.extend((0..4).map(|bit| format!("PF{bit}")));
    let mut names: Vec<_> = chip.pads.iter().map(|pad| pad.name.clone()).collect();
    names.sort_by_key(|name| (name[1..2].to_string(), name[2..].parse::<u32>().unwrap()));
    assert_eq!(names, pads);
}

/// DS13867 rev 4 table 16: PB6's AF8 carries two names, and table 18 gives
/// PC14 EVENTOUT, a signal of no peripheral, at AF15.
#[test]
fn pads_carry_functions_by_alternate_function_number() {
    let chip = description();
    let pb6 = chip.pad("PB6").unwrap();
    let af8: Vec<_> = pb6
        .functions
        .iter()
        .filter(|function| function.af == Some(8))
        .map(|function| format!("{}.{}", function.peripheral.as_deref().unwrap(), function.signal))
        .collect();
    assert_eq!(af8, ["SPI1.MOSI", "SPI1.I2S_SD"]);
    let pc14 = chip.pad("PC14").unwrap();
    let af15: Vec<_> = pc14.functions.iter().filter(|function| function.af == Some(15)).collect();
    assert_eq!(af15.len(), 1);
    assert_eq!(af15[0].peripheral, None);
    assert_eq!(af15[0].signal, "EVENTOUT");
}
