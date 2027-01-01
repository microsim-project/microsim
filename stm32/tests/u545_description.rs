//! The STM32U545's description against ST's SVD of it, the witness. Every
//! difference is a mistake in one of the two, or something that only other
//! chips of the series have, and is listed here with the section of RM0456
//! rev 7 or DS14216 rev 5 that decides which.

use std::collections::BTreeSet;
use std::path::Path;

use microsim_core::units::Voltage;
use microsim_desc::{Chip, Reset};

/// The U545's description, as the crate's files give it.
fn description() -> Chip {
    microsim_stm32::u5::stm32u545().unwrap_or_else(|error| panic!("{error}"))
}

/// ST's SVD `file` of a chip of the series. Panics, saying how to fetch it, if
/// the submodule is missing: a test that skips would pass without checking
/// anything.
pub fn svd(file: &str) -> microsim_svd::Device {
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../resources/stm/stm32u5/svd").join(file);
    let xml = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
            path.display()
        )
    });
    let mut device = microsim_svd::parse(&xml).unwrap();
    device.peripherals.retain(|peripheral| !is_secure_alias(peripheral));
    device
}

/// Whether a peripheral of the SVD is the secure alias of another, 0x1000_0000
/// above it. The description leaves these out (ENG-1558).
fn is_secure_alias(peripheral: &microsim_svd::Peripheral) -> bool {
    peripheral.name.starts_with("SEC_")
}

/// Whether `theirs`, a name in an SVD, is the peripheral `name` of RM0456.
fn is_named(theirs: &str, name: &str) -> bool {
    theirs == name || theirs == svd_name(name)
}

/// The name of a peripheral in some of the SVDs, where that differs from
/// RM0456's.
fn svd_name(name: &str) -> &str {
    match name {
        "ADC12" => "ADC12_Common",
        "DCACHE1" => "DCACHE",
        "DLYBOS1" => "DLYBOS",
        "DLYBSD1" => "DLYBSD",
        "ICACHE" => "ICache",
        "SDMMC1" => "SDMMC",
        name => name,
    }
}

fn show(reset: Reset) -> String {
    format!("{:#010X}/{:#010X}", reset.value, reset.defined)
}

/// Every way the description and the SVD differ, one line each.
pub fn differences(chip: &Chip, svd: &microsim_svd::Device) -> Vec<String> {
    let mut differences = Vec::new();
    for theirs in &svd.peripherals {
        if !chip.peripherals.iter().any(|ours| is_named(&theirs.name, &ours.name)) {
            differences.push(format!("{}: only in the SVD", theirs.name));
        }
    }
    for ours in &chip.peripherals {
        let Some(theirs) = svd.peripherals.iter().find(|p| is_named(&p.name, &ours.name)) else {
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

/// The differences of a chip with one comparator, one amplifier and the filters
/// 0 and 1, but for what the SVD has of the others, which are not on the
/// STM32U535 and STM32U545: RM0456 rev 7 tables 6, 353 and 367.
pub fn differences_of_first(chip: &Chip, svd: &microsim_svd::Device) -> Vec<String> {
    let is_other = |name: &str| {
        let filter = name
            .strip_prefix("MDF_")
            .and_then(|name| name.find(|c: char| c.is_ascii_digit()).map(|at| &name[at..at + 1]));
        name.starts_with("COMP2_")
            || name.starts_with("OPAMP2_")
            || filter.is_some_and(|filter| filter > "1")
    };
    let mut differences = differences(chip, svd);
    let before = differences.len();
    differences.retain(|line| {
        let name =
            line.split_once(": SVD has ").and_then(|(_, register)| register.split(' ').next());
        !name.is_some_and(is_other)
    });
    // Four filters of 16 registers, COMP2_CSR, and three of OPAMP2.
    assert_eq!(before - differences.len(), 4 * 16 + 1 + 3);
    differences
}

/// Where the description and the SVD differ, and why the description is
/// right. The sections and tables are RM0456 rev 7's.
pub const DIFFERENCES: &[&str] = &[
    // Table 6: the FDCAN1's message RAM, which has no registers.
    "FDCAN1_RAM: only in the SVD",
    // The core's own debug control block.
    "DCB: only in the SVD",
    // Table 6 gives ADC12 0x4202_8000 to 0x4202_83FF. Section 33.7: the common
    // registers start at 0x300.
    "ADC1: size Some(100), SVD Some(CC)",
    "ADC12: size Some(100), SVD Some(14)",
    // Table 189: the comparator is EXTI line 17. Table 186: vector 95 is the
    // FPU's, which SYSCFG masks, and 132 and 133 the GPU2D's, which the chip
    // does not have (table 6).
    "COMP: interrupts [], SVD [72]",
    // Section 25.4.2: "0xXXXX XXXX".
    "CORDIC.WDATA: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    // Section 35.7.15: "0x00XX 00XX".
    "DAC1.CCR: reset 0x00000000/0xFF00FF00, SVD 0x00000000/0xFFFFFFFF",
    // Section 75.12.4 and ES0587 rev 6 table 2: REV_ID is 0x1001 or 0x1003.
    "DBGMCU.IDCODE: reset 0x10036455/0xFFFFFFFF, SVD 0x10026455/0xFFFFFFFF",
    // "0xXXXX 0001".
    "DBGMCU.SR: reset 0x00000001/0x0000FFFF, SVD 0x00000001/0xFFFFFFFF",
    // "0xXXXX XXXX".
    "DBGMCU.DBG_AUTH_HOST: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    "DBGMCU.DBG_AUTH_DEVICE: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    // Table 189: the comparator is EXTI line 17. Table 186: vector 95 is the
    // FPU's, which SYSCFG masks, and 132 and 133 the GPU2D's, which the chip
    // does not have (table 6).
    "EXTI: interrupts [1, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 72, 125], SVD [1, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 95, 125, 132, 133]",
    // Table 186. The SVD gives FDCAN1's vectors to its RAM.
    "FDCAN1: interrupts [39, 40], SVD []",
    // Table 186: vector 7 is FLASH_S.
    "FLASH: interrupts [6, 7], SVD [6]",
    // Sections 7.9.14, 7.9.15 and 7.9.17 to 7.9.24: "0xXXXX XXXX", loaded from
    // the option bytes.
    "FLASH.NSBOOTADD0R: reset 0x00000000/0x00000000, SVD 0x0000000F/0x0000000F",
    "FLASH.NSBOOTADD1R: reset 0x00000000/0x00000000, SVD 0x0000000F/0x0000000F",
    "FLASH.SECWM1R1: reset 0x00000000/0x00000000, SVD 0xFF00FF00/0xFF00FF00",
    "FLASH.SECWM1R2: reset 0x00000000/0x00000000, SVD 0x0F000F00/0x0F000F00",
    "FLASH.WRP1AR: reset 0x00000000/0x00000000, SVD 0x0F00FF00/0x0F00FF00",
    "FLASH.WRP1BR: reset 0x00000000/0x00000000, SVD 0x0F00FF00/0x0F00FF00",
    "FLASH.SECWM2R1: reset 0x00000000/0x00000000, SVD 0xFF00FF00/0xFF00FF00",
    "FLASH.SECWM2R2: reset 0x00000000/0x00000000, SVD 0x0F000F00/0x0F000F00",
    "FLASH.WRP2AR: reset 0x00000000/0x00000000, SVD 0x0F00FF00/0x0F00FF00",
    "FLASH.WRP2BR: reset 0x00000000/0x00000000, SVD 0x0F00FF00/0x0F00FF00",
    // Sections 13.4.1 and 13.4.13 give ports G and H of the STM32U535 and
    // STM32U545 values of their own, as they have fewer pins.
    "GPIOG.MODER: reset 0xFFFFFFF0/0xFFFFFFFF, SVD 0xFFFFFFFF/0xFFFFFFFF",
    "GPIOG.SECCFGR: reset 0x0000FFFC/0xFFFFFFFF, SVD 0x0000FFFF/0xFFFFFFFF",
    "GPIOH.MODER: reset 0x000000CF/0xFFFFFFFF, SVD 0xFFFFFFFF/0xFFFFFFFF",
    "GPIOH.SECCFGR: reset 0x0000000B/0xFFFFFFFF, SVD 0x0000FFFF/0xFFFFFFFF",
    // Table 186: vector 8 is that of the GTZCs, whose flags TZIC has. The SVD
    // gives it to MPCBB1.
    "GTZC1_MPCBB1: interrupts [], SVD [8]",
    "GTZC1_TZIC: interrupts [8], SVD []",
    "GTZC2_TZIC: interrupts [8], SVD []",
    // Section 51.6.7: "0x0000 0002 (HASH_CSR0)".
    "HASH.CSR0: reset 0x00000002/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Section 18.8.3.
    "LPDMA1.RCFGLOCKR: not in the SVD",
    // Section 67.7.9: "0x0000 00C0" with the FIFO disabled, as it is after a
    // reset. The SVD has the value with it enabled, section 67.7.8.
    "LPUART1.ISR: reset 0x000000C0/0xFFFFFFFF, SVD 0x008000C0/0xFFFFFFFF",
    // Table 6 note 3: the chip has filters 0 and 1 only. DS14216 rev 5 section
    // 3.19.1 counts 114 interrupt channels, which leaves the other filters'
    // out.
    "MDF1: interrupts [102, 103], SVD [102, 103, 104, 105, 121, 122]",
    // Section 52.6. The SVD has it as an alternate of R4ENDADDR, which is at
    // 0xB8.
    "OTFDEC1.R3NONCER0: not in the SVD",
    // Table 186: DCMI and PSSI share vector 119.
    "PSSI: interrupts [119], SVD []",
    // Section 42.5.7.
    "PSSI.DR: reset 0x00000000/0xFFFFFFFF, SVD 0xC0000000/0xFFFFFFFF",
    // Section 10.10.42.
    "PWR.CR5: not in the SVD",
    // Section 6.6.1: "0x0000 000X".
    "RAMCFG.M1CR: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    "RAMCFG.M2CR: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    "RAMCFG.M3CR: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    "RAMCFG.M4CR: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    "RAMCFG.M5CR: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    "RAMCFG.M6CR: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    // Sections 6.6.1, 6.6.3 and 6.6.10: x = 1 to 7. The chip has no SRAM6.
    "RAMCFG.M7CR: not in the SVD",
    "RAMCFG.M7ISR: not in the SVD",
    "RAMCFG.M7ERKEYR: not in the SVD",
    // Sections 11.8.7 and 11.8.29 to 11.8.31 give the STM32U535 and STM32U545
    // values of their own. The SVD has those of larger chips.
    "RCC.CFGR2: reset 0x00000000/0xFFFFFFFF, SVD 0x00006000/0xFFFFFFFF",
    "RCC.AHB1ENR: reset 0xD0000100/0xFFFFFFFF, SVD 0xD0200100/0xFFFFFFFF",
    "RCC.AHB2ENR1: reset 0x40000000/0xFFFFFFFF, SVD 0xC0000000/0xFFFFFFFF",
    "RCC.AHB2ENR2: reset 0x00000000/0xFFFFFFFF, SVD 0x80000000/0xFFFFFFFF",
    // Section 11.8.49: "0x0000 X000 (for the other STM32U5 Series devices)".
    "RCC.BDCR: reset 0x00000000/0xFFFF0FFF, SVD 0x00000000/0xFFFFFFFF",
    // Sections 48.7.1, 48.7.4 and 48.7.5.
    "RNG.CR: reset 0x00800D00/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "RNG.NSCR: not in the SVD",
    "RNG.HTCR: reset 0x000072AC/0xFFFFFFFF, SVD 0x00006274/0xFFFFFFFF",
    // Section 50.7 has no such register.
    "SAES: SVD has DPACFGR at 0x100",
    // Table 186: vector 95 is the FPU's, which SYSCFG masks. The SVD gives it
    // to the EXTI.
    "SYSCFG: interrupts [95], SVD []",
    // Sections 15.3.2, 15.3.8 and 15.3.10 give the STM32U535 and STM32U545
    // values of their own.
    "SYSCFG.CFGR1: reset 0x00000000/0xFFFFFFFF, SVD 0x10000000/0xFFFFFFFF",
    // Section 15.3.7: "0x0000 000X (bit 0 not affected by system reset)".
    "SYSCFG.MESR: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    // Sections 15.3.2, 15.3.8 and 15.3.10 give the STM32U535 and STM32U545
    // values of their own.
    "SYSCFG.CCCSR: reset 0x0000000A/0xFFFFFFFF, SVD 0x0000002A/0xFFFFFFFF",
    "SYSCFG.CCCR: reset 0x00007878/0xFFFFFFFF, SVD 0x00787878/0xFFFFFFFF",
    // Sections 15.3.12 and 15.3.13: for the OTG_HS, which the chip does not
    // have (table 6). On those that do, the model has them without a
    // description.
    "SYSCFG: SVD has SYSCFG_OTGHSPHYCR at 0x74",
    "SYSCFG: SVD has SYSCFG_OTGHSPHYTUNER2 at 0x7C",
    // Sections 54.6.1, 54.6.6, 54.6.13 and 54.6.15 show 16 bits, as section
    // 55.5.1 does for TIM2, whose registers have 32 in the SVD. Section 54.6:
    // the registers take words.
    "TIM1.CR1: reset 0x00000000/0xFFFFFFFF, SVD 0x00000000/0x0000FFFF",
    "TIM1.CR1: 32 bits, SVD 16",
    "TIM1.EGR: reset 0x00000000/0xFFFFFFFF, SVD 0x00000000/0x0000FFFF",
    "TIM1.EGR: 32 bits, SVD 16",
    "TIM1.PSC: reset 0x00000000/0xFFFFFFFF, SVD 0x00000000/0x0000FFFF",
    "TIM1.PSC: 32 bits, SVD 16",
    "TIM1.RCR: reset 0x00000000/0xFFFFFFFF, SVD 0x00000000/0x0000FFFF",
    "TIM1.RCR: 32 bits, SVD 16",
    // Sections 56.7.19 and 56.7.20.
    "TIM15.AF1: reset 0x00000001/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM15.AF2: reset 0x00000000/0xFFFFFFFF, SVD 0x00000001/0xFFFFFFFF",
    // Sections 56.8.18 to 56.8.21.
    "TIM16.AF2: reset 0x00000000/0xFFFFFFFF, SVD 0x00000001/0xFFFFFFFF",
    "TIM16.OR1: not in the SVD",
    "TIM16.DCR: reset 0x00000000/0xFFFFFFFF, SVD 0x00000001/0xFFFFFFFF",
    "TIM16.DMAR: reset 0x00000000/0xFFFFFFFF, SVD 0x00000001/0xFFFFFFFF",
    "TIM17.AF2: reset 0x00000000/0xFFFFFFFF, SVD 0x00000001/0xFFFFFFFF",
    "TIM17.OR1: not in the SVD",
    "TIM17.DCR: reset 0x00000000/0xFFFFFFFF, SVD 0x00000001/0xFFFFFFFF",
    "TIM17.DMAR: reset 0x00000000/0xFFFFFFFF, SVD 0x00000001/0xFFFFFFFF",
    // Sections 54.6.1, 54.6.6, 54.6.13 and 54.6.15 show 16 bits, as section
    // 55.5.1 does for TIM2, whose registers have 32 in the SVD. Section 54.6:
    // the registers take words.
    "TIM8.CR1: reset 0x00000000/0xFFFFFFFF, SVD 0x00000000/0x0000FFFF",
    "TIM8.CR1: 32 bits, SVD 16",
    "TIM8.EGR: reset 0x00000000/0xFFFFFFFF, SVD 0x00000000/0x0000FFFF",
    "TIM8.EGR: 32 bits, SVD 16",
    "TIM8.PSC: reset 0x00000000/0xFFFFFFFF, SVD 0x00000000/0x0000FFFF",
    "TIM8.PSC: 32 bits, SVD 16",
    "TIM8.RCR: reset 0x00000000/0xFFFFFFFF, SVD 0x00000000/0x0000FFFF",
    "TIM8.RCR: 32 bits, SVD 16",
    // Section 66.8.10: "0x0XX0 00C0".
    "UART4.ISR: reset 0x000000C0/0xF00FFFFF, SVD 0x028000C0/0xFFFFFFFF",
    "UART5.ISR: reset 0x000000C0/0xF00FFFFF, SVD 0x028000C0/0xFFFFFFFF",
    "USART1.ISR: reset 0x000000C0/0xF00FFFFF, SVD 0x028000C0/0xFFFFFFFF",
    "USART3.ISR: reset 0x000000C0/0xF00FFFFF, SVD 0x028000C0/0xFFFFFFFF",
    // Section 36.5.2: "0x0000 00XX".
    "VREFBUF.CCR: reset 0x00000000/0xFFFFFF00, SVD 0x00000000/0xFFFFFFFF",
];

#[test]
fn the_description_differs_from_the_svd_only_where_the_manual_says_so() {
    let differences = differences_of_first(&description(), &svd("STM32U545.svd"));
    assert_eq!(differences, DIFFERENCES);
}

/// The registers of the kinds that have been compared with the manual one by
/// one. The others' only name the register in a fault, until a model needs
/// them.
const CHECKED_KINDS: &[&str] =
    &["dbgmcu", "exti", "flash", "gpio", "icache", "pwr", "rcc", "syscfg"];

#[test]
fn only_registers_of_other_kinds_are_unchecked() {
    assert_eq!(unchecked(&description()), [""; 0]);
}

/// What is unchecked in `chip`, but for the registers of other kinds.
pub fn unchecked(chip: &Chip) -> Vec<String> {
    let unchecked = chip.unchecked().into_iter();
    unchecked
        .filter(|entry| !entry.starts_with("register ") || has_checked_kind(chip, entry))
        .collect()
}

/// Whether an unchecked register belongs to a peripheral of a checked kind.
fn has_checked_kind(chip: &Chip, entry: &str) -> bool {
    let (name, _) = entry["register ".len()..].split_once('.').unwrap();
    let peripheral = chip.peripherals.iter().find(|peripheral| peripheral.name == name).unwrap();
    CHECKED_KINDS.contains(&&peripheral.kind[..])
}

/// DS14216 rev 5 table 33.
#[test]
fn the_supplies_are_in_the_ranges_of_table_33() {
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
        ("VBAT", Some(1650), None, Some(3600)),
        ("VDD", Some(1710), None, Some(3600)),
        ("VDDA", Some(0), None, Some(3600)),
        ("VDDIO2", Some(0), None, Some(3600)),
        ("VDDSMPS", Some(1710), None, Some(3600)),
        ("VDDUSB", Some(0), None, Some(3600)),
    ];
    assert_eq!(ranges, given);
}

/// DS14216 rev 5 section 3.19.1: the NVIC handles "up to 114 maskable interrupt
/// channels".
#[test]
fn the_interrupts_are_as_many_as_the_datasheet_counts() {
    let chip = description();
    let vectors: BTreeSet<_> =
        chip.peripherals.iter().flat_map(|p| &p.interrupts).map(|i| i.number).collect();
    assert_eq!(vectors.len(), 114);
}

/// RM0456 rev 7 section 7.9.13: the "ST production value" of FLASH_OPTR is
/// 0x1FEF_F8AA, whose TZEN, bit 31, is 0.
#[test]
fn the_chip_is_shipped_with_trustzone_off() {
    let chip = description();
    let options = chip.fuses.iter().find(|fuse| fuse.name == "OPTR").unwrap();
    let tzen = options.fields.iter().find(|field| field.name == "TZEN").unwrap();
    assert_eq!((options.shipped, tzen.mask()), (0x1FEF_F8AA, 0x8000_0000));
}

/// DS14216 rev 5 tables 28 and 29 give the pads of ports A to C, D, E, G and H
/// their alternate functions. NRST is a pad of its own.
#[test]
fn the_chip_has_the_pads_of_the_alternate_function_tables() {
    let chip = description();
    let mut pads: Vec<_> =
        "ABCDE".chars().flat_map(|port| (0..16).map(move |bit| format!("P{port}{bit}"))).collect();
    pads.extend((2..16).map(|bit| format!("PG{bit}")));
    pads.extend([0, 1, 3].map(|bit| format!("PH{bit}")));
    pads.sort_unstable();
    let mut names: Vec<_> =
        chip.pads.iter().filter(|pad| pad.name != "NRST").map(|pad| pad.name.clone()).collect();
    names.sort_unstable();
    assert_eq!(names, pads);
}

/// The functions of `pad` at alternate function `af`, as `USART1.TX`.
fn functions(chip: &Chip, pad: &str, af: u8) -> Vec<String> {
    let functions = &chip.pad(pad).unwrap().functions;
    let at_af = functions.iter().filter(|function| function.af == Some(af));
    at_af
        .map(|function| match &function.peripheral {
            Some(peripheral) => format!("{peripheral}.{}", function.signal),
            None => function.signal.clone(),
        })
        .collect()
}

/// DS14216 rev 5 tables 28 and 29.
#[test]
fn pads_carry_functions_by_alternate_function_number() {
    let chip = description();
    for (pad, af, expected) in [
        ("PA5", 1, &["TIM2.CH1"] as &[_]),
        ("PA8", 0, &["RCC.MCO"]),
        ("PA9", 7, &["USART1.TX"]),
        ("PA10", 7, &["USART1.RX"]),
        ("PA13", 0, &["SWDIO"]),
        ("PB4", 0, &["JTRST"]),
        ("PC6", 10, &["DCMI.D0", "PSSI.D0"]),
    ] {
        assert_eq!(functions(&chip, pad, af), expected, "{pad} AF{af}");
    }
}

/// DS14216 rev 5 tables 28 and 29: every pad has EVENTOUT at AF15.
#[test]
fn every_pad_carries_eventout_at_af15() {
    let chip = description();
    for pad in chip.pads.iter().filter(|pad| pad.name != "NRST") {
        assert_eq!(functions(&chip, &pad.name, 15), ["EVENTOUT"], "{}", pad.name);
    }
}
