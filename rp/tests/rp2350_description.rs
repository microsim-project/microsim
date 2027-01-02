//! The RP2350's description against Raspberry Pi's SVD of it, the witness, and
//! against tables of the RP2350 datasheet, build f6dffdf503a8, that the SVD
//! does not have.

use std::collections::BTreeSet;
use std::path::Path;

use microsim_core::units::Voltage;
use microsim_desc::{Chip, Core, Reset, Security};

fn description() -> Chip {
    microsim_rp::rp2350::description().unwrap_or_else(|error| panic!("{error}"))
}

/// Raspberry Pi's SVD of the RP2350, from the Pico SDK. Panics, saying how to
/// fetch it, if the submodule is missing: a test that skips would pass without
/// checking anything.
fn svd() -> microsim_svd::Device {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../resources/raspberrypi/rp2350/svd/RP2350.svd");
    let xml = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
            path.display()
        )
    });
    // The SVD has no reset mask but for the registers it gives no value for.
    let defaults = microsim_svd::Defaults { reset_mask: Some(0xFFFF_FFFF) };
    microsim_svd::parse_with(&xml, defaults).unwrap()
}

/// The SVD's name for a peripheral, where it differs from the datasheet's.
fn svd_name(name: &str) -> &str {
    match name {
        "USBCTRL_REGS" => "USB",
        name => name,
    }
}

fn show(reset: Reset) -> String {
    format!("{:#010X}/{:#010X}", reset.value, reset.defined)
}

/// Every way the description and the SVD differ, one line each.
fn differences(chip: &Chip, svd: &microsim_svd::Device) -> BTreeSet<String> {
    let mut differences = BTreeSet::new();
    for theirs in &svd.peripherals {
        if !chip.peripherals.iter().any(|ours| svd_name(&ours.name) == theirs.name) {
            differences.insert(format!("{}: only in the SVD", theirs.name));
        }
    }
    for ours in &chip.peripherals {
        let name = &ours.name;
        let Some(theirs) = svd.peripherals.iter().find(|p| p.name == svd_name(name)) else {
            differences.insert(format!("{name}: not in the SVD"));
            continue;
        };
        if ours.base != Some(theirs.base_address) {
            differences
                .insert(format!("{name}: base {:X?}, SVD {:#X}", ours.base, theirs.base_address));
        }
        let our_interrupts: BTreeSet<_> = ours.interrupts.iter().map(|i| i.number).collect();
        let their_interrupts: BTreeSet<_> = theirs.interrupts.iter().map(|i| i.value).collect();
        if our_interrupts != their_interrupts {
            differences
                .insert(format!("{name}: interrupts {our_interrupts:?}, SVD {their_interrupts:?}"));
        }
        for register in &ours.registers {
            let offset = register.address - theirs.base_address;
            let Some(their) = theirs.registers.iter().find(|r| r.offset == offset) else {
                differences.insert(format!("{name}.{}: not in the SVD", register.name));
                continue;
            };
            if register.name != their.name {
                differences.insert(format!("{name}.{}: SVD {}", register.name, their.name));
            }
            let their_reset =
                Reset { value: their.reset_value & their.reset_mask, defined: their.reset_mask };
            let our_reset =
                Reset { value: register.reset.value & register.reset.defined, ..register.reset };
            if our_reset != their_reset {
                differences.insert(format!(
                    "{name}.{}: reset {}, SVD {}",
                    register.name,
                    show(our_reset),
                    show(their_reset)
                ));
            }
            if register.size != their.size {
                differences.insert(format!(
                    "{name}.{}: {} bits, SVD {}",
                    register.name, register.size, their.size
                ));
            }
        }
        for their in &theirs.registers {
            if !ours.registers.iter().any(|r| r.address - theirs.base_address == their.offset) {
                differences
                    .insert(format!("{name}: SVD has {} at {:#X}", their.name, their.offset));
            }
        }
    }
    differences
}

/// Where the description and the SVD differ, and why the description is right.
/// The sections and tables are the datasheet's.
const DIFFERENCES: &[&str] = &[
    // Section 12.4.3.4: the FIFO is empty until the ADC writes to it, though
    // table 1176 has EMPTY as 0 too.
    "ADC.FCS: reset 0x00000100/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Section 12.4.7: ERR and VAL are "undef".
    "ADC.FIFO: reset 0x00000000/0xFFFF7000, SVD 0x00000000/0xFFFFFFFF",
    // Section 8.1.7: SRC of CLK_REF_CTRL is "undef".
    "CLOCKS.CLK_REF_CTRL: reset 0x00000000/0xFFFFFFFC, SVD 0x00000000/0xFFFFFFFF",
    // Section 12.6.10: "undef", bits 4 to 0. The rest is reserved.
    "DMA.N_CHANNELS: reset 0x00000000/0xFFFFFFE0, SVD 0x00000000/0x00000000",
    // Section 12.11.8: EMPTY and FULL are "undef".
    "HSTX_FIFO.STAT: reset 0x00000000/0xFFFFFCFF, SVD 0x00000000/0xFFFFFFFF",
    // Section 13.9: "undef" bits.
    "OTP.BIST: reset 0x0FFF0000/0xBFFFE000, SVD 0x0FFF0000/0xFFFFFFFF",
    "OTP.DBG: reset 0x00000000/0xFFFFEF04, SVD 0x00000000/0xFFFFFFFF",
    "OTP.SBPI_STATUS: reset 0x00000000/0xFF00EFFF, SVD 0x00000000/0xFFFFFFFF",
    // Section 13.1: a memory, which the description has among the memories.
    "OTP_DATA: only in the SVD",
    "OTP_DATA_RAW: only in the SVD",
    // Section 11.7: the sizes in DBG_CFGINFO are "undef", as are bits 15 to 0
    // of SMx_INSTR, whose others are reserved. INTR has the TX FIFOs not full,
    // as FSTAT does, though table 1071 gives 0.
    "PIO0.DBG_CFGINFO: reset 0x10000000/0xFFC0F0C0, SVD 0x10000000/0xFFFFFFFF",
    "PIO0.INTR: reset 0x000000F0/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "PIO0.SM0_INSTR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    "PIO0.SM1_INSTR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    "PIO0.SM2_INSTR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    "PIO0.SM3_INSTR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    "PIO1.DBG_CFGINFO: reset 0x10000000/0xFFC0F0C0, SVD 0x10000000/0xFFFFFFFF",
    "PIO1.INTR: reset 0x000000F0/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "PIO1.SM0_INSTR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    "PIO1.SM1_INSTR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    "PIO1.SM2_INSTR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    "PIO1.SM3_INSTR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    "PIO2.DBG_CFGINFO: reset 0x10000000/0xFFC0F0C0, SVD 0x10000000/0xFFFFFFFF",
    "PIO2.INTR: reset 0x000000F0/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "PIO2.SM0_INSTR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    "PIO2.SM1_INSTR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    "PIO2.SM2_INSTR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    "PIO2.SM3_INSTR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    // Section 2.2.7: the Cortex-M33's own registers and their Non-secure alias.
    "PPB: only in the SVD",
    "PPB_NS: only in the SVD",
    // Section 8.3.11: "undef" bits.
    "ROSC.CTRL: reset 0x00000AA0/0xFF000FFF, SVD 0x00000AA0/0xFFFFFFFF",
    "ROSC.DIV: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    "ROSC.STATUS: reset 0x00000000/0xFFFEEFFF, SVD 0x00000000/0xFFFFFFFF",
    // Section 3.1.1: the Non-secure SIO is another view of the same block. The
    // description has its interrupts with the SIO's.
    "SIO: interrupts {25, 26, 27, 28, 29}, SVD {25, 26, 29}",
    "SIO_NS: only in the SVD",
    // Section 12.3.5: DATA is "undef", and the rest reserved.
    "SPI0.SSPDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    "SPI1.SSPDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0x00000000",
    // Section 12.15.2.3: SWDO is "undef".
    "SYSCFG.DBGFORCE: reset 0x00000006/0xFFFFFFFE, SVD 0x00000006/0xFFFFFFFF",
    // Section 8.5.2: RUNNING of each CTRL and the COUNTs are "undef".
    "TICKS.PROC0_COUNT: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0x00000000",
    "TICKS.PROC0_CTRL: reset 0x00000000/0xFFFFFFFD, SVD 0x00000000/0xFFFFFFFF",
    "TICKS.PROC1_COUNT: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0x00000000",
    "TICKS.PROC1_CTRL: reset 0x00000000/0xFFFFFFFD, SVD 0x00000000/0xFFFFFFFF",
    "TICKS.RISCV_COUNT: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0x00000000",
    "TICKS.RISCV_CTRL: reset 0x00000000/0xFFFFFFFD, SVD 0x00000000/0xFFFFFFFF",
    "TICKS.TIMER0_COUNT: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0x00000000",
    "TICKS.TIMER0_CTRL: reset 0x00000000/0xFFFFFFFD, SVD 0x00000000/0xFFFFFFFF",
    "TICKS.TIMER1_COUNT: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0x00000000",
    "TICKS.TIMER1_CTRL: reset 0x00000000/0xFFFFFFFD, SVD 0x00000000/0xFFFFFFFF",
    "TICKS.WATCHDOG_COUNT: reset 0x00000000/0xFFFFFE00, SVD 0x00000000/0x00000000",
    "TICKS.WATCHDOG_CTRL: reset 0x00000000/0xFFFFFFFD, SVD 0x00000000/0xFFFFFFFF",
    // Section 12.1.8: "undef" bits.
    "UART0.UARTDR: reset 0x00000000/0xFFFFF000, SVD 0x00000000/0xFFFFFFFF",
    "UART0.UARTFR: reset 0x00000090/0xFFFFFEF8, SVD 0x00000090/0xFFFFFFFF",
    "UART0.UARTICR: reset 0x00000000/0xFFFFF800, SVD 0x00000000/0xFFFFFFFF",
    "UART0.UARTMIS: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    "UART0.UARTRIS: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    "UART1.UARTDR: reset 0x00000000/0xFFFFF000, SVD 0x00000000/0xFFFFFFFF",
    "UART1.UARTFR: reset 0x00000090/0xFFFFFEF8, SVD 0x00000090/0xFFFFFFFF",
    "UART1.UARTICR: reset 0x00000000/0xFFFFF800, SVD 0x00000000/0xFFFFFFFF",
    "UART1.UARTMIS: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    "UART1.UARTRIS: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    // Section 12.7.3.7: the USB controller's DPSRAM, which the description has
    // among the memories.
    "USB_DEVICE_DPRAM: only in the SVD",
    // Not a block of the chip: the SVD puts the interrupts here that no other
    // one has, of the cross-trigger interfaces and the spare ones.
    "VIRTUAL: only in the SVD",
    // Section 8.2.8: "undef" bits.
    "XOSC.CTRL: reset 0x00000000/0xFF000000, SVD 0x00000000/0xFFFFFFFF",
    "XOSC.STARTUP: reset 0x00000000/0xFFEFC000, SVD 0x00000000/0xFFFFFFFF",
    "XOSC.STATUS: reset 0x00000000/0xFFFFEFFC, SVD 0x00000000/0xFFFFFFFF",
];

#[test]
fn the_description_differs_from_the_svd_only_where_the_datasheet_says_so() {
    let mut expected: BTreeSet<_> = DIFFERENCES.iter().map(ToString::to_string).collect();
    // Section 13.9: the lock state of each page is "undef", bits 3 to 0.
    expected.extend((0..64).map(|page| {
        format!("OTP.SW_LOCK{page}: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF")
    }));
    let found = differences(&description(), &svd());
    let unexpected: Vec<_> = found.difference(&expected).collect();
    let missing: Vec<_> = expected.difference(&found).collect();
    assert_eq!((unexpected, missing), (vec![], vec![]));
}

/// Section 3.7.2: "SECEXT: Security extensions", "MPU_NS: 8 non-secure MPU
/// regions", "MPU_S: 8 secure MPU regions", "SAU: 8 SAU regions", "IRQ: 52
/// external interrupts" and "IRQLVL: 4 exception priority bits". Table 206: the
/// CPUID's fields 0x41, 0x1, 0xF, 0xD21 and 0.
#[test]
fn the_default_core_is_the_cortex_m33_of_section_3_7_2() {
    let Core::Armv8m(core) = description().core else { panic!("not an ARMv8-M core") };
    assert_eq!(core.cpuid, 0x41 << 24 | 0x1 << 20 | 0xF << 16 | 0xD21 << 4);
    assert_eq!((core.interrupts, core.priority_bits, core.mpu_regions), (52, 4, 8));
    assert_eq!(core.security, Some(Security { sau_regions: 8, mpu_regions: 8 }));
    assert!(core.dsp && core.fpu);
}

/// Section 5.4.1 has the RISC-V entry point at 0x7DFC. Table 387: NUM_IRQS is
/// 52. Table 394: BASE, the upper 30 bits of MTVEC, resets to 0x1FFF.
#[test]
fn the_alternative_core_is_the_hazard3_of_section_3_8() {
    let Some(Core::Hazard3(core)) = description().alternative_core else { panic!("not a Hazard3") };
    assert_eq!((core.reset_vector, core.mtvec, core.interrupts), (0x7DFC, 0x1FFF << 2, 52));
}

/// Table 1: the RP2350A has 30 GPIOs in a QFN-60, and the RP2350B 48 in a
/// QFN-80.
#[test]
fn each_part_has_the_gpios_of_table_1() {
    let chip = description();
    for (part, package, pins, gpios) in [("RP2350A", "QFN60", 60, 30), ("RP2350B", "QFN80", 80, 48)]
    {
        assert_eq!(chip.part(part).unwrap().package, package);
        let package = chip.packages.iter().find(|given| given.name == package).unwrap();
        // the exposed pad is one more
        assert_eq!(package.count, pins + 1);
        let bonded: BTreeSet<_> = package
            .pins
            .iter()
            .flat_map(|(_, pads)| pads)
            .filter(|pad| pad.starts_with("GPIO"))
            .cloned()
            .collect();
        let expected: BTreeSet<_> = (0..gpios).map(|gpio| format!("GPIO{gpio}")).collect();
        assert_eq!(bonded, expected, "{part}");
    }
}

/// Table 1679, and figure 2 for pins 1 and 54 of the QFN-60, which the table
/// has wrong.
#[test]
fn iovdd_is_on_the_pins_of_figures_2_and_3() {
    let chip = description();
    let expected: [(&str, &[&str]); 2] = [
        ("QFN60", &["1", "11", "20", "30", "38", "45"]),
        ("QFN80", &["5", "15", "24", "29", "41", "50", "60", "76"]),
    ];
    for (name, expected) in expected {
        let package = chip.packages.iter().find(|given| given.name == name).unwrap();
        let supplies = package.supplies.iter();
        let pins: Vec<_> = supplies
            .filter(|(_, supplies)| supplies.contains(&"IOVDD".to_owned()))
            .map(|(pin, _)| &pin[..])
            .collect();
        assert_eq!(pins, expected, "{name}");
    }
}

#[test]
fn the_supplies_are_in_the_ranges_of_table_1688() {
    let chip = description();
    let ranges: Vec<_> = chip
        .supplies
        .iter()
        .filter_map(|supply| {
            let mv = |volts: Option<Voltage>| volts.map(|volts| volts.as_uv() / 1000);
            let range = supply.range?;
            Some((&supply.name[..], mv(range.minimum), mv(range.typical), mv(range.maximum)))
        })
        .collect();
    let given = [
        ("ADC_AVDD", Some(1620), Some(3300), Some(3630)),
        ("DVDD", Some(1050), Some(1100), Some(1160)),
        ("IOVDD", Some(1620), None, Some(3630)),
        ("QSPI_IOVDD", Some(1620), None, Some(3630)),
        ("USB_OTP_VDD", Some(3135), Some(3300), Some(3630)),
        ("VREG_AVDD", Some(3135), Some(3300), Some(3630)),
        ("VREG_VIN", Some(2700), Some(3300), Some(5500)),
    ];
    assert_eq!(ranges, given);
}

/// Only what a model uses may be marked as checked.
#[test]
fn only_the_peripherals_with_a_model_are_checked() {
    let chip = description();
    let checked = chip.peripherals.iter().filter(|peripheral| peripheral.checked);
    let mut checked: Vec<_> = checked.map(|peripheral| &peripheral.name[..]).collect();
    checked.sort_unstable();
    let modelled = [
        "ACCESSCTRL",
        "ADC",
        "BOOTRAM",
        "CLOCKS",
        "DMA",
        "EPPB",
        "I2C0",
        "I2C1",
        "IO_BANK0",
        "IO_QSPI",
        "OTP",
        "PADS_BANK0",
        "PADS_QSPI",
        "PIO0",
        "PIO1",
        "PIO2",
        "PLL_SYS",
        "PLL_USB",
        "POWMAN",
        "PSM",
        "PWM",
        "QMI",
        "RESETS",
        "ROSC",
        "SHA256",
        "SIO",
        "SPI0",
        "SPI1",
        "SYSCFG",
        "SYSINFO",
        "TICKS",
        "TIMER0",
        "TIMER1",
        "TRNG",
        "UART0",
        "UART1",
        "USBCTRL_REGS",
        "WATCHDOG",
        "XIP_CTRL",
        "XOSC",
    ];
    assert_eq!(checked, modelled);
}
