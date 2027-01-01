//! The LPC55S69's description against NXP's SVD, the witness, and against the
//! user manual, UM11126 rev 2.8, and the data sheet, LPC55S6x rev 2.5, which
//! decide where they differ.

use std::collections::BTreeMap;
use std::path::Path;

use microsim_core::units::Voltage;
use microsim_desc::{Chip, Core, Peripheral};
use microsim_lpc::lpc55s69::device;
use microsim_svd::Device;

/// NXP's SVD of CPU0. Panics, saying how to fetch it, if the submodule is
/// missing: a test that skips would pass without checking anything.
fn svd() -> Device {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../resources/nxp/lpc55/svd/LPC55S69_cm33_core0.xml");
    let xml = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
            path.display()
        )
    });
    microsim_svd::parse(&xml).unwrap()
}

/// The offsets of the registers of `ours`, with whether each is checked.
fn offsets(ours: &Peripheral) -> BTreeMap<u32, bool> {
    let base = ours.base.unwrap();
    ours.registers.iter().map(|register| (register.address - base, register.checked)).collect()
}

/// Every way the peripherals, their addresses and their interrupts differ from
/// the SVD's, and the offsets at which only one of the two has a register, one
/// line each.
fn differences(chip: &Chip, svd: &Device) -> Vec<String> {
    let mut differences = Vec::new();
    for theirs in &svd.peripherals {
        if chip.peripheral(&theirs.name).is_none() {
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
            differences.push(format!("{name}: SVD has it at {:#X}", theirs.base_address));
        }
        let mut our_lines: Vec<_> = ours.interrupts.iter().map(|line| line.number).collect();
        let mut their_lines: Vec<_> = theirs.interrupts.iter().map(|line| line.value).collect();
        our_lines.sort();
        their_lines.sort();
        if our_lines != their_lines {
            differences.push(format!("{name}: interrupts {our_lines:?}, SVD {their_lines:?}"));
        }
        let offsets = offsets(ours);
        for offset in offsets.keys() {
            if !theirs.registers.iter().any(|register| register.offset == *offset) {
                differences.push(format!("{name}: SVD has nothing at {offset:#X}"));
            }
        }
        for register in &theirs.registers {
            if !offsets.contains_key(&register.offset) {
                differences.push(format!("{name}: SVD has {}", register.name));
            }
        }
    }
    differences
}

/// The registers' names are the manual's, which often differ from the SVD's.
#[test]
fn the_lpc55s69_matches_nxps_svd_but_for_known_differences() {
    let mut expected: Vec<String> = Vec::new();
    // They are the core's, or memory: section 7.3 has the protected flash
    // region.
    for name in [
        "FLASH_CFPA_SCRATCH",
        "FLASH_CFPA0",
        "FLASH_CFPA1",
        "FLASH_CMPA",
        "FLASH_KEY_STORE",
        "NVIC",
        "SCB",
        "SCnSCB",
        "SAU",
        "MPU",
    ] {
        expected.push(format!("{name}: only in the SVD"));
    }
    // Table 8: interrupt 0 is that of the brown-out detector and of the flash
    // controller too, 49 that of the hypervisor, and 53 that of the secure
    // violations, which the SVD gives the secure PINT.
    expected.push("ANACTRL: interrupts [0], SVD []".into());
    expected.push("FLASH: interrupts [0], SVD []".into());
    expected.push("AHB_SECURE_CTRL: interrupts [49, 53], SVD []".into());
    expected.push("SECPINT: interrupts [50, 51], SVD [49, 50, 51, 53]".into());
    // Table 8 has the USBs' NEEDCLK once. They are with the devices.
    expected.push("USBFSH: interrupts [28], SVD [27, 28]".into());
    expected.push("USBHSH: interrupts [47], SVD [47, 48]".into());
    // Table 421, note 1: "DMA1 applies to channels 0-9".
    for channel in 10..23 {
        for register in ["CFG", "CTLSTAT", "XFERCFG"] {
            expected.push(format!("DMA1: SVD has CHANNEL{channel}_{register}"));
        }
    }
    // Table 38: DICE_REG0 to 7, SWD_ACCESS_CPU0 and SWD_ACCESS_CPU1.
    for offset in (0x900..0x920).step_by(4).chain([0xFB4, 0xFB8]) {
        expected.push(format!("SYSCON: SVD has nothing at {offset:#X}"));
    }
    // Table 832: USB1_VBUS_DET_STAT.
    expected.push("USBPHY: SVD has nothing at 0xD0".into());
    let mut found = differences(device(), &svd());
    found.sort();
    expected.sort();
    assert_eq!(found, expected);
}

/// The registers whose bit tables in the manual decide against the SVD: FMCCR,
/// table 113, CLOCK_CTRL, table 140, of which bit 0 is undefined, DEVICE_ID0,
/// table 153, DIEID, table 154, and the match registers of the OS event timer,
/// tables 593 and 594, VERID of the ADC, table 714, and of the RNG its number,
/// which is random, and ONLINE_TEST_VAL, table 1014, and PWRCTRL of
/// the PUF, table 966.
const NOT_AS_IN_THE_SVD: [&str; 10] = [
    "SYSCON.FMCCR",
    "SYSCON.CLOCK_CTRL",
    "SYSCON.DEVICE_ID0",
    "SYSCON.DIEID",
    "OSTIMER.MATCH_L",
    "OSTIMER.MATCH_H",
    "ADC0.VERID",
    "RNG.RANDOM_NUMBER",
    "RNG.ONLINE_TEST_VAL",
    "PUF.PWRCTRL",
];

/// The same of the Flexcomm interfaces, without the number: the ID in PSELID,
/// table 599, the reset value of STAT, table 631, "the size for the USART FIFO
/// is 16 entries", table 650, and SIZE of FIFOCFG with 0x1 for an SPI, table
/// 662, and INTSTAT and ID of an I2C, table 606.
const NOT_AS_IN_THE_SVD_OF_A_FLEXCOMM: [&str; 6] =
    ["FLEXCOMM.PSELID", "USART.STAT", "USART.FIFOSIZE", "SPI.FIFOCFG", "I2C.INTSTAT", "I2C.ID"];

/// Whether the manual decides against the SVD for the register `name`: also for
/// those of the GPIO and the secure GPIO that read the pins, tables 344 and
/// 357, for whose reset value the manual has "ext".
fn is_not_as_in_the_svd(name: &str) -> bool {
    let of_pins = name.trim_start_matches("SEC").strip_prefix("GPIO.").is_some_and(|register| {
        ["B", "W", "PIN", "MPIN"].iter().any(|name| register.starts_with(name))
    });
    let (peripheral, register) = name.split_once('.').unwrap();
    let kind = peripheral.trim_end_matches(|c: char| c.is_ascii_digit());
    of_pins
        || NOT_AS_IN_THE_SVD.contains(&name)
        || NOT_AS_IN_THE_SVD_OF_A_FLEXCOMM.contains(&&format!("{kind}.{register}")[..])
}

/// A checked register has a reset value on which the manual and the SVD agree,
/// but for those.
#[test]
fn checked_registers_reset_to_what_the_svd_says() {
    let svd = svd();
    for ours in &device().peripherals {
        let theirs = svd.peripheral(&ours.name).unwrap();
        for register in ours.registers.iter().filter(|register| register.checked) {
            let offset = register.address - theirs.base_address;
            let found = theirs.registers.iter().find(|their| their.offset == offset);
            if let Some(their) = found {
                let reset = (register.reset.value, register.reset.defined);
                let name = format!("{}.{}", ours.name, register.name);
                let svd = (their.reset_value & their.reset_mask, their.reset_mask);
                assert_eq!(reset == svd, !is_not_as_in_the_svd(&name), "{name}");
            }
        }
    }
}

/// Section 3.2: "Eight programmable interrupt priority levels", which is 3
/// bits. Table 8: interrupts up to 59. Section 1.2: a Cortex-M33 r0p3 with the
/// FPU and the DSP instructions, where the SVD says r2p0, which there is not.
#[test]
fn the_core_has_the_options_of_the_manual() {
    let Core::Armv8m(core) = &device().core else { panic!("it is a Cortex-M33") };
    assert_eq!((core.cpuid, core.interrupts, core.priority_bits), (0x410F_D213, 60, 3));
    assert_eq!((core.dsp, core.fpu, core.mpu_regions), (true, true, 8));
    let security = core.security.unwrap();
    assert_eq!((security.sau_regions, security.mpu_regions), (8, 8));
    let cpu = svd().cpu.unwrap();
    assert_eq!((&cpu.name[..], &cpu.revision[..]), ("CM33", "r2p0"));
    assert_eq!((cpu.nvic_prio_bits, cpu.fpu_present, cpu.mpu_present), (3, true, true));
}

/// Data sheet table 3. PIO1_5 is bit 37 of the GPIO, as its word pin register
/// is that of bit 5 of port 1 (UM11126 table 344).
#[test]
fn the_packages_have_the_pins_of_the_data_sheet() {
    let pads = |name: &str| {
        let package = device().packages.iter().find(|package| package.name == name).unwrap();
        let pads = package.pins.iter().flat_map(|(_, pads)| pads);
        (package.count, pads.filter(|pad| pad.starts_with("PIO")).count())
    };
    // The exposed pad is one more in two of them.
    assert_eq!(pads("HLQFP100"), (101, 64));
    assert_eq!(pads("HTQFP64"), (65, 36));
    assert_eq!(pads("VFBGA98"), (98, 64));
    assert_eq!(pads("VFBGA59"), (59, 37));
    let port = device().every_pad().find(|pad| pad.name == "PIO1_5").unwrap().port.clone().unwrap();
    assert_eq!((&port.peripheral[..], port.bit), ("GPIO", 37));
}

/// Data sheet table 14.
#[test]
fn vdd_ranges_from_1_8_to_3_6_v() {
    let chip = device();
    for part in &chip.parts {
        let supplies = chip.supply_pins_of(part);
        for name in ["VDD", "VBAT_DCDC", "VBAT_PMU", "VDDA"] {
            let supply = supplies.iter().find(|supply| supply.name == name).unwrap();
            let range = supply.range.as_ref().expect("it has a range");
            assert_eq!(range.minimum, Some(Voltage::from_mv(1800)), "{name} of {}", part.name);
            assert_eq!(range.maximum, Some(Voltage::from_mv(3600)), "{name} of {}", part.name);
        }
    }
}
