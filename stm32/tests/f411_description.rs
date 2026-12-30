//! The STM32F411xE's description against ST's SVD of the STM32F411, the
//! witness. Every difference is a mistake in one of the two, and is listed
//! here with the section of RM0383 rev 4 or DS10314 rev 8 that decides
//! which.
//!
//! The kind files are drafts from the SVD, unchecked until a model uses
//! them, so the differences are the chip file's.

use std::path::Path;

use microsim_core::units::Voltage;
use microsim_desc::{Chip, Reset};
use microsim_stm32::Family;

/// The F411xE's description, as the crate's files give it.
fn description() -> Chip {
    microsim_stm32::f4::stm32f411xe().unwrap_or_else(|error| panic!("{error}"))
}

/// ST's SVD of the F411. Panics, saying how to fetch it, if the submodule is
/// missing: a test that skips would pass without checking anything.
fn svd() -> microsim_svd::Device {
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../resources/stm/stm32f4/svd/STM32F411.svd");
    let xml = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
            path.display()
        )
    });
    let mut device = microsim_svd::parse(&xml).unwrap();
    merge_usb(&mut device);
    device
}

/// Move the registers of the SVD's other three peripherals of the USB OTG FS
/// into its OTG_FS_GLOBAL, at their offsets in the one block of RM0383 rev 4
/// table 1.
fn merge_usb(device: &mut microsim_svd::Device) {
    let (parts, mut others): (Vec<_>, Vec<_>) = std::mem::take(&mut device.peripherals)
        .into_iter()
        .partition(|p| ["OTG_FS_HOST", "OTG_FS_DEVICE", "OTG_FS_PWRCLK"].contains(&&p.name[..]));
    let usb = others.iter_mut().find(|p| p.name == "OTG_FS_GLOBAL").unwrap();
    for part in parts {
        let offset = part.base_address - usb.base_address;
        usb.registers.extend(part.registers.into_iter().map(|mut register| {
            register.offset += offset;
            register
        }));
    }
    device.peripherals = others;
}

/// The SVD's name for a peripheral, where it differs from RM0383's.
fn svd_name(name: &str) -> &str {
    match name {
        "OTG_FS" => "OTG_FS_GLOBAL",
        "DBGMCU" => "DBG",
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
/// right. The sections and tables are RM0383 rev 4's.
const DIFFERENCES: &[&str] = &[
    // Sections 11.12.15 and 11.12.16: the chip has one ADC, whose common
    // register ADC_CCR is at 0x304 of its block.
    "ADC_Common: only in the SVD",
    // Table 1: the chip has no TIM8.
    "TIM8: only in the SVD",
    // Table 1: ADC1's block is 0x4001_2000 to 0x4001_23FF.
    "ADC1: size Some(400), SVD Some(51)",
    "ADC1.CCR: not in the SVD",
    // Section 23.6.1: DEV_ID is 0x431.
    "DBGMCU.IDCODE: reset 0x10006431/0xFFFFFFFF, SVD 0x10006411/0xFFFFFFFF",
    // Table 37: vector 3 is the RTC's wake-up.
    "DMA1: interrupts [11, 12, 13, 14, 15, 16, 17, 47], SVD [3, 11, 12, 13, 14, 15, 16, 17, 47]",
    // Table 37: vectors 3 and 41 are the RTC's wake-up and alarms, which reach
    // the core through EXTI lines 22 and 17.
    "EXTI: interrupts [1, 2, 3, 6, 7, 8, 9, 10, 23, 40, 41], SVD [1, 2, 6, 7, 8, 9, 10, 23, 40]",
    // Section 3.8.6: "The option bits are loaded with values from flash
    // memory".
    "FLASH.OPTCR: reset 0x00000000/0x00000000, SVD 0x00000014/0xFFFFFFFF",
    // Section 8.4.3: "0x0C00 0000 for port A".
    "GPIOA.OSPEEDR: reset 0x0C000000/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Section 8.4.5: "0x0000 XXXX", its low half the pins' levels.
    "GPIOA.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOB.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOC.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOD.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOE.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOH.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    // Section 18.6.10.
    "I2C1.FLTR: not in the SVD",
    "I2C2.FLTR: not in the SVD",
    "I2C3.FLTR: not in the SVD",
    // Section 20.5.9: "0000 0010 (0x0002)".
    "I2S2ext.I2SPR: reset 0x00000002/0xFFFFFFFF, SVD 0x0000000A/0xFFFFFFFF",
    "I2S3ext.I2SPR: reset 0x00000002/0xFFFFFFFF, SVD 0x0000000A/0xFFFFFFFF",
    // Table 1: the block is 0x5000_0000 to 0x5003_FFFF. Section 22.16.2: the
    // reset values, and OTG_FS_GRXSTSP at 0x020.
    "OTG_FS: size Some(40000), SVD Some(400)",
    "OTG_FS.GOTGCTL: reset 0x00010000/0xFFFFFFFF, SVD 0x00000800/0xFFFFFFFF",
    "OTG_FS.GUSBCFG: reset 0x00001440/0xFFFFFFFF, SVD 0x00000A00/0xFFFFFFFF",
    "OTG_FS.GRSTCTL: reset 0x80000000/0xFFFFFFFF, SVD 0x20000000/0xFFFFFFFF",
    "OTG_FS.GRXSTSP: not in the SVD",
    "OTG_FS.GCCFG: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "OTG_FS.CID: reset 0x00001200/0xFFFFFFFF, SVD 0x00001000/0xFFFFFFFF",
    "OTG_FS.HPTXFSIZ: reset 0x02000400/0xFFFFFFFF, SVD 0x02000600/0xFFFFFFFF",
    "OTG_FS.DIEPTXF1: reset 0x02000200/0xFFFFFFFF, SVD 0x02000400/0xFFFFFFFF",
    "OTG_FS.DIEPTXF2: reset 0x02000200/0xFFFFFFFF, SVD 0x02000400/0xFFFFFFFF",
    "OTG_FS.DIEPTXF3: reset 0x02000200/0xFFFFFFFF, SVD 0x02000400/0xFFFFFFFF",
    // Section 5.4.1: "0x0000 8000", VOS at scale 2.
    "PWR.CR: reset 0x00008000/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Section 6.3.1: "0x0000 XX81 where X is undefined".
    "RCC.CR: reset 0x00000083/0xFFFF00FF, SVD 0x00000083/0xFFFFFFFF",
    // Sections 6.3.9 and 6.3.13 to 6.3.16. The SVD's values have bits that the
    // chip lacks, such as AHB1ENR's bit 20. The manual's values of AHB1LPENR
    // and APB2LPENR lack bits that the chip has: `rcc.toml` has what an
    // STM32F411RET6 reads.
    "RCC.AHB1ENR: reset 0x00000000/0xFFFFFFFF, SVD 0x00100000/0xFFFFFFFF",
    "RCC.AHB1LPENR: reset 0x0061909F/0xFFFFFFFF, SVD 0x7E6791FF/0xFFFFFFFF",
    "RCC.AHB2LPENR: reset 0x00000080/0xFFFFFFFF, SVD 0x000000F1/0xFFFFFFFF",
    "RCC.APB1LPENR: reset 0x10E2C80F/0xFFFFFFFF, SVD 0x36FEC9FF/0xFFFFFFFF",
    "RCC.APB2LPENR: reset 0x00177931/0xFFFFFFFF, SVD 0x00075F33/0xFFFFFFFF",
    // Section 6.3.20: "0x2400 3000". An STM32F411RET6 reads 0x2400_3010.
    "RCC.PLLI2SCFGR: reset 0x24003010/0xFFFFFFFF, SVD 0x20003000/0xFFFFFFFF",
    // Section 6.3.21.
    "RCC.DCKCFGR: not in the SVD",
    // Table 37, as for EXTI.
    "RTC: interrupts [], SVD [41]",
    // Section 20.5.9, as for I2S2ext.
    "SPI1.I2SPR: reset 0x00000002/0xFFFFFFFF, SVD 0x0000000A/0xFFFFFFFF",
    "SPI2.I2SPR: reset 0x00000002/0xFFFFFFFF, SVD 0x0000000A/0xFFFFFFFF",
    "SPI3.I2SPR: reset 0x00000002/0xFFFFFFFF, SVD 0x0000000A/0xFFFFFFFF",
    "SPI4.I2SPR: reset 0x00000002/0xFFFFFFFF, SVD 0x0000000A/0xFFFFFFFF",
    "SPI5.I2SPR: reset 0x00000002/0xFFFFFFFF, SVD 0x0000000A/0xFFFFFFFF",
    // Section 7.2.1: "0x0000 000X", X the memory mode that the BOOT pins
    // select.
    "SYSCFG.MEMRMP: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    // Table 37: TIM9, TIM10 and TIM11 share TIM1's vectors 24 to 26, which the
    // SVD gives TIM1 twice. Sections 12.4.12, 13.4.12, 14.4.10 and 14.5.9:
    // TIMx_ARR resets to 0xFFFF, and to 0xFFFF_FFFF in the 32-bit TIM2 and
    // TIM5.
    "TIM1: interrupts [24, 25, 26, 27], SVD [24, 25, 25, 26, 26, 27]",
    "TIM1.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM10: interrupts [25], SVD []",
    "TIM10.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM11: interrupts [26], SVD []",
    "TIM11.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM2.ARR: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Table 37: vector 70 is DMA2's stream 7.
    "TIM3: interrupts [29], SVD [29, 70]",
    "TIM3.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM4.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM5.ARR: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM9: interrupts [24], SVD []",
    "TIM9.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Table 58: TIM9 has no TIMx_CR2.
    "TIM9: SVD has CR2 at 0x4",
    // Section 19.6.1 and the SVD both give USART_SR 0x00C0_0000, whose bits are
    // reserved. TXE and TC are its bits 7 and 6. Section 19.6.2 gives USART_DR
    // "0xXXXX XXXX".
    "USART1.SR: reset 0x000000C0/0xFFFFFFFF, SVD 0x00C00000/0xFFFFFFFF",
    "USART1.DR: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    "USART2.SR: reset 0x000000C0/0xFFFFFFFF, SVD 0x00C00000/0xFFFFFFFF",
    "USART2.DR: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    "USART6.SR: reset 0x000000C0/0xFFFFFFFF, SVD 0x00C00000/0xFFFFFFFF",
    "USART6.DR: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
];

#[test]
fn the_description_differs_from_the_svd_only_where_the_manual_says_so() {
    let differences = differences(&description(), &svd());
    assert_eq!(differences, DIFFERENCES);
}

/// What is unchecked, and why.
#[test]
fn what_is_unchecked_is_known() {
    let chip = description();
    let unchecked: Vec<_> = chip
        .unchecked()
        .into_iter()
        .filter(|entry| !entry.starts_with("register ") || modelled(&chip, entry))
        .collect();
    assert_eq!(unchecked, [""; 0]);
}

/// Whether an unchecked register belongs to a peripheral that Microsim
/// models. Others' registers only name the register in a fault.
fn modelled(chip: &Chip, entry: &str) -> bool {
    let (name, _) = entry["register ".len()..].split_once('.').unwrap();
    let peripheral = chip.peripherals.iter().find(|peripheral| peripheral.name == name).unwrap();
    microsim_stm32::model(Family::F4, &peripheral.kind).is_some()
}

/// DS10314 rev 8 table 14.
#[test]
fn the_supplies_are_in_the_ranges_of_table_14() {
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
        ("VDD", Some(1700), None, Some(3600)),
        ("VDDA", Some(1700), None, Some(3600)),
    ];
    assert_eq!(ranges, given);
}
