//! The nRF52840's description against Nordic's SVD, the witness, and against
//! the product specification, 4413_417 v1.11, which decides where they differ.

use std::path::Path;

use microsim_core::units::Voltage;
use microsim_desc::{Chip, Core, Reset};
use microsim_nrf::nrf52840::device;
use microsim_svd::Device;

/// Nordic's SVD of the nRF52840. Panics, saying how to fetch it, if the
/// submodule is missing: a test that skips would pass without checking
/// anything.
fn svd() -> Device {
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../resources/nordic/nrf52/svd/nrf52840.svd");
    let xml = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
            path.display()
        )
    });
    microsim_svd::parse(&xml).unwrap()
}

/// Every way the description and the SVD differ, one line each.
fn differences(chip: &Chip, svd: &Device) -> Vec<String> {
    let mut differences = Vec::new();
    for theirs in &svd.peripherals {
        if !chip.peripherals.iter().any(|ours| ours.name == theirs.name) {
            differences.push(format!("{}: only in the SVD", theirs.name));
        }
    }
    for ours in &chip.peripherals {
        let name = &ours.name;
        let Some(theirs) = svd.peripheral(name) else {
            differences.push(format!("{name}: not in the SVD"));
            continue;
        };
        if ours.base != Some(theirs.base_address) {
            let (ours, theirs) = (ours.base, theirs.base_address);
            differences.push(format!("{name}: base {ours:X?}, SVD {theirs:#X}"));
        }
        let size = theirs.address_blocks.iter().map(|block| block.offset + block.size).max();
        if ours.size != size {
            differences.push(format!("{name}: size {:X?}, SVD {size:X?}", ours.size));
        }
        let our_lines: Vec<_> = ours.interrupts.iter().map(|line| line.number).collect();
        let their_lines: Vec<_> = theirs.interrupts.iter().map(|line| line.value).collect();
        if our_lines != their_lines {
            differences.push(format!("{name}: interrupts {our_lines:?}, SVD {their_lines:?}"));
        }
        for register in &ours.registers {
            let offset = register.address - theirs.base_address;
            let of_theirs = theirs.registers.iter().find(|their| {
                their.offset == offset && their.name.replace('.', "_") == register.name
            });
            let Some(their) = of_theirs else {
                differences.push(format!("{name}.{}: not in the SVD", register.name));
                continue;
            };
            let reset = Reset { value: their.reset_value, defined: their.reset_mask };
            if (register.reset, register.size) != (reset, their.size) {
                differences.push(format!(
                    "{name}.{}: {:X?} of {} bits, SVD {reset:X?} of {}",
                    register.name, register.reset, register.size, their.size
                ));
            }
        }
        for their in &theirs.registers {
            if !ours.registers.iter().any(|r| r.address - theirs.base_address == their.offset) {
                let name = their.name.replace('.', "_");
                differences.push(format!("{}: SVD has {name}", ours.name));
            }
        }
    }
    differences
}

/// The registers that the SVD has and the chip does not.
fn only_in_the_svd() -> Vec<String> {
    let mut only: Vec<String> = Vec::new();
    let mut add = |name: &str, registers: &[&str]| {
        only.extend(registers.iter().map(|register| format!("{name}: SVD has {register}")));
    };
    // Section 6.30.5: "This timer instance has 4 CC registers (CC[0..3])".
    for timer in ["TIMER0", "TIMER1", "TIMER2"] {
        let of_4_and_5 = [
            "TASKS_CAPTURE4",
            "TASKS_CAPTURE5",
            "EVENTS_COMPARE4",
            "EVENTS_COMPARE5",
            "CC4",
            "CC5",
        ];
        add(timer, &of_4_and_5);
    }
    // Section 6.22.10: "CC[0..2] implemented, CC[3] not implemented".
    add("RTC0", &["EVENTS_COMPARE3", "CC3"]);
    // Section 6.25.6: "Not supported: > 8 Mbps data rate, CSNPOL register, DCX
    // functionality, IFTIMING.x registers, hardware CSN control (PSEL.CSN),
    // stalling mechanism during AHB bus contention."
    for spim in ["SPIM0", "SPIM1", "SPIM2"] {
        let of_spim3 = [
            "STALLSTAT",
            "PSEL_CSN",
            "IFTIMING_RXDELAY",
            "IFTIMING_CSNDUR",
            "CSNPOL",
            "PSELDCX",
            "DCXCNT",
        ];
        add(spim, &of_spim3);
    }
    // Section 6.9.2: "P1.00 to P1.15 implemented".
    let of_p0: Vec<_> = (16..32).map(|pin| format!("PIN_CNF{pin}")).collect();
    add("P1", &of_p0.iter().map(|name| &name[..]).collect::<Vec<_>>());
    // Sections 4.1.1 and 6.27.1 give the FPU's and the software interrupts no
    // registers. The SVD's format asks for one.
    for name in ["FPU", "SWI0", "SWI1", "SWI2", "SWI3", "SWI4", "SWI5"] {
        add(name, &["UNUSED"]);
    }
    only
}

#[test]
fn the_nrf52840_matches_nordics_svd_but_for_known_differences() {
    let mut expected = only_in_the_svd();
    // Sections 4.2.4 and 6.1.1: the base addresses of P0 and P1 are in one
    // block of 4 kB.
    expected.push("P0: size None, SVD Some(1000)".into());
    expected.push("P1: size None, SVD Some(1000)".into());
    let mut found = differences(device(), &svd());
    found.sort();
    expected.sort();
    assert_eq!(found, expected);
}

/// The CPUID is in no document: the chip file says where it is from.
#[test]
fn only_the_core_is_unchecked() {
    assert_eq!(device().unchecked(), ["core"]);
}

/// Section 4.1.2: 48 vectors, 3 priority bits, no bit-banding, an MPU and an
/// FPU. The SVD's CPU agrees on what it gives.
#[test]
fn the_core_has_the_options_of_section_4_1_2() {
    let Core::Armv7m(core) = &device().core else { panic!("it is a Cortex-M4") };
    assert_eq!((core.interrupts, core.priority_bits), (48, 3));
    assert_eq!((core.dsp, core.fpu, core.mpu, core.bit_band), (true, true, true, false));
    let cpu = svd().cpu.unwrap();
    assert_eq!((&cpu.name[..], &cpu.revision[..]), ("CM4", "r0p1"));
    assert_eq!((cpu.nvic_prio_bits, cpu.fpu_present, cpu.mpu_present), (3, true, true));
}

/// Section 4.2.4: a peripheral's interrupt has the number of its ID, which is
/// the number of its block of 4 kB (section 6.1.1).
#[test]
fn every_interrupt_has_the_number_of_its_peripherals_block() {
    for peripheral in &device().peripherals {
        for interrupt in &peripheral.interrupts {
            let id = peripheral.base.unwrap() >> 12 & 0xFF;
            assert_eq!(interrupt.number, id, "{}", peripheral.name);
        }
    }
}

/// Section 5.3.8.1: VDD in normal voltage mode.
#[test]
fn vdd_ranges_from_1_7_to_3_6_v() {
    let chip = device();
    for part in &chip.parts {
        let supplies = chip.supply_pins_of(part);
        let vdd = supplies
            .iter()
            .find(|supply| supply.name.split('/').any(|name| name == "VDD"))
            .unwrap();
        let range = vdd.range.as_ref().expect("VDD has a range");
        assert_eq!(range.minimum, Some(Voltage::from_mv(1700)), "{}", part.name);
        assert_eq!(range.maximum, Some(Voltage::from_mv(3600)), "{}", part.name);
    }
}

/// Tables 61 to 63: the pins of each package, with the pads of the ports among
/// them. The aQFN73 has all 48, and the WLCSP too.
#[test]
fn the_packages_have_the_pins_of_section_7_1() {
    let pins = |name: &str| {
        let package = device().packages.iter().find(|package| package.name == name).unwrap();
        let pads = package.pins.iter().flat_map(|(_, pads)| pads);
        let of_ports = pads.filter(|pad| pad.starts_with("P0.") || pad.starts_with("P1."));
        (package.count, of_ports.count(), package.unconnected.clone())
    };
    assert_eq!(pins("aQFN73"), (73, 48, vec!["N24".to_owned()]));
    assert_eq!(pins("QFN48"), (48, 30, vec!["28".to_owned()]));
    assert_eq!(pins("WLCSP"), (94, 48, vec!["F2".to_owned()]));
}
