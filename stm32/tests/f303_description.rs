//! The STM32F303xE's description against ST's SVD of the STM32F303, the
//! witness. Every difference is a mistake in one of the two, and is listed
//! here with the section of RM0316 rev 10 or DocID026415 rev 5 that decides
//! which.
//!
//! The kind files are drafts from the SVD, unchecked until a model uses
//! them, so the differences are the chip file's.

use std::path::Path;

use microsim_core::units::Voltage;
use microsim_desc::{Chip, Reset};
use microsim_stm32::Family;

/// The F303xE's description, as the crate's files give it.
fn description() -> Chip {
    microsim_stm32::f3::stm32f303xe().unwrap_or_else(|error| panic!("{error}"))
}

/// ST's SVD of the F303. Panics, saying how to fetch it, if the submodule is
/// missing: a test that skips would pass without checking anything.
fn svd() -> microsim_svd::Device {
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../resources/stm/stm32f3/svd/STM32F303.svd");
    let xml = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
            path.display()
        )
    });
    microsim_svd::parse(&xml).unwrap()
}

/// The SVD's name for a peripheral, where it differs from RM0316's.
fn svd_name(name: &str) -> &str {
    match name {
        "FLASH" => "Flash",
        "DAC1" => "DAC",
        "USB" => "USB_FS",
        "SYSCFG" | "COMP" | "OPAMP" => "SYSCFG_COMP_OPAMP",
        name => name,
    }
}

/// Where a peripheral starts in the SVD's peripheral of [`svd_name`]: RM0316
/// rev 10 sections 17.5.1 and 18.4.1 put COMP1_CSR at 0x1C and OPAMP1_CSR at
/// 0x38 of SYSCFG's block.
fn svd_offset(name: &str) -> u32 {
    match name {
        "COMP" => 0x1C,
        "OPAMP" => 0x38,
        _ => 0,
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
        if ours.base != Some(theirs.base_address + svd_offset(name)) {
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
        // A register of an SVD peripheral that several of ours share is in
        // the first of them only.
        let sharers = chip.peripherals.iter().filter(|other| svd_name(&other.name) == theirs.name);
        if sharers.clone().next().map(|first| &first.name) != Some(name) {
            continue;
        }
        let registers: Vec<_> = sharers.flat_map(|sharer| &sharer.registers).collect();
        for their in &their_registers {
            if !registers.iter().any(|r| r.address - theirs.base_address == their.offset) {
                differences.push(format!("{name}: SVD has {} at {:#X}", their.name, their.offset));
            }
        }
    }
    differences
}

/// Where the description and the SVD differ, and why the description is
/// right.
const DIFFERENCES: &[&str] = &[
    // RM0316 rev 10 table 82: vector 18 is ADC1 and ADC2's, whose ISRs flag it.
    // The SVD gives it to their common registers.
    "ADC1: interrupts [18], SVD []",
    "ADC1_2: interrupts [], SVD [18]",
    "ADC2: interrupts [18], SVD []",
    // RM0316 rev 10 section 31.1: "14 filter banks for single CAN".
    "CAN: SVD has F14R1 at 0x2B0",
    "CAN: SVD has F14R2 at 0x2B4",
    "CAN: SVD has F15R1 at 0x2B8",
    "CAN: SVD has F15R2 at 0x2BC",
    "CAN: SVD has F16R1 at 0x2C0",
    "CAN: SVD has F16R2 at 0x2C4",
    "CAN: SVD has F17R1 at 0x2C8",
    "CAN: SVD has F17R2 at 0x2CC",
    "CAN: SVD has F18R1 at 0x2D0",
    "CAN: SVD has F18R2 at 0x2D4",
    "CAN: SVD has F19R1 at 0x2D8",
    "CAN: SVD has F19R2 at 0x2DC",
    "CAN: SVD has F20R1 at 0x2E0",
    "CAN: SVD has F20R2 at 0x2E4",
    "CAN: SVD has F21R1 at 0x2E8",
    "CAN: SVD has F21R2 at 0x2EC",
    "CAN: SVD has F22R1 at 0x2F0",
    "CAN: SVD has F22R2 at 0x2F4",
    "CAN: SVD has F23R1 at 0x2F8",
    "CAN: SVD has F23R2 at 0x2FC",
    "CAN: SVD has F24R1 at 0x300",
    "CAN: SVD has F24R2 at 0x304",
    "CAN: SVD has F25R1 at 0x308",
    "CAN: SVD has F25R2 at 0x30C",
    "CAN: SVD has F26R1 at 0x310",
    "CAN: SVD has F26R2 at 0x314",
    "CAN: SVD has F27R1 at 0x318",
    "CAN: SVD has F27R2 at 0x31C",
    // RM0316 rev 10 table 3: SYSCFG, COMP and OPAMP share a 1 Kbyte block, so
    // the description gives none of them one. Table 82: vectors 64 to 66 are
    // the comparators' through EXTI lines 21, 22 and 29 to 33, and EXTI_PR
    // flags them, as COMPx_CSR has no flag. Vector 81 is the FPU's, which
    // SYSCFG_CFGR1's FPU_IE bits enable (section 12.1.1).
    "COMP: size None, SVD Some(400)",
    "COMP: interrupts [], SVD [64, 65, 66]",
    // Section 12.1.8: SYSCFG_CFGR3 is on the STM32F303x6/8 and STM32F328 only.
    "COMP: SVD has SYSCFG_CFGR3 at 0x50",
    // RM0316 rev 10 table 82: vector 54 is TIM6's and DAC1's underrun, 24 to
    // 26 TIM1's and TIM15 to TIM17's, 8 EXTI2's and the TSC's, 2 RTC's tamper
    // and timestamp, and 19 and 20 the USB's and the bxCAN's. The SVD gives a
    // shared vector to one peripheral.
    "DAC1: interrupts [54], SVD []",
    // RM0316 rev 10 section 33.6.1: DEV_ID 0x446 for the STM32F303xD/E, and
    // REV_ID 0x1003 for revision Y.
    "DBGMCU.IDCODE: reset 0x10030446/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // RM0316 rev 10 section 13.1: "a DMA2 with 5 channels".
    "DMA2: SVD has CCR6 at 0x6C",
    "DMA2: SVD has CNDTR6 at 0x70",
    "DMA2: SVD has CPAR6 at 0x74",
    "DMA2: SVD has CMAR6 at 0x78",
    "DMA2: SVD has CCR7 at 0x80",
    "DMA2: SVD has CNDTR7 at 0x84",
    "DMA2: SVD has CPAR7 at 0x88",
    "DMA2: SVD has CMAR7 at 0x8C",
    // RM0316 rev 10 table 82: vector 1 is the PVD through EXTI line 16, which
    // EXTI_PR flags, as PWR has no flag, and vectors 2, 3 and 41 are the RTC's
    // through lines 19, 20 and 17 (section 27.5). Vector 76 is the USB's
    // remapped wakeup, which USB_ISTR flags.
    "EXTI: interrupts [1, 2, 3, 6, 7, 8, 9, 10, 23, 40, 41, 64, 65, 66], SVD [2, 6, 7, 8, 9, 10, 23, \
     40, 76]",
    // RM0316 rev 10 sections 14.3.7 to 14.3.12 and table 84: EXTI_IMR2 to
    // EXTI_PR2 are at 0x20 to 0x34. The SVD has them at 0x18 to 0x2C, so
    // its RTSR2 is at the manual's IMR2. A revision Y STM32F303RET6 on a
    // NUCLEO-F303RE has EXTI_IMR2 at 0x20, resetting to 0x0000_000C, not
    // section 14.3.7's 0xFFFF_FFFC.
    "EXTI.IMR2: reset 0x0000000C/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "EXTI.SWIER2: not in the SVD",
    "EXTI.PR2: not in the SVD",
    "EXTI: SVD has IMR2 at 0x18",
    "EXTI: SVD has EMR2 at 0x1C",
    // Sections 4.5.2 and 4.5.3: "Reset value: 0xXXXX XXXX". Section 4.5.7:
    // FLASH_OBR "0xXXXX XX0X", as programmed in the option bytes.
    "FLASH.KEYR: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    "FLASH.OPTKEYR: reset 0x00000000/0x00000000, SVD 0x00000000/0xFFFFFFFF",
    "FLASH.OBR: reset 0x00000000/0x000000F0, SVD 0xFFFFFF02/0xFFFFFFFF",
    // RM0316 rev 10 sections 11.4.1, 11.4.3 and 11.4.4: port A's MODER resets
    // to 0xA800_0000, OSPEEDR to 0x0C00_0000 and PUPDR to 0x6400_0000, port
    // B's to 0x0000_0280, 0x0000_00C0 and 0x0000_0100.
    "GPIOA.MODER: reset 0xA8000000/0xFFFFFFFF, SVD 0x28000000/0xFFFFFFFF",
    "GPIOA.OSPEEDR: reset 0x0C000000/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "GPIOA.PUPDR: reset 0x64000000/0xFFFFFFFF, SVD 0x24000000/0xFFFFFFFF",
    // RM0316 rev 10 section 11.4.5: IDR resets to 0x0000_XXXX, its low half the
    // pins' levels. The SVD gives 0.
    "GPIOA.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOB.MODER: reset 0x00000280/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "GPIOB.OSPEEDR: reset 0x000000C0/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "GPIOB.PUPDR: reset 0x00000100/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "GPIOB.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOC.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOD.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOE.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOF.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOG.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOH.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    // The SVD gives I2C1 vector 31 twice.
    "I2C1: interrupts [31, 32], SVD [31, 31, 32]",
    "OPAMP: size None, SVD Some(400)",
    "OPAMP: interrupts [], SVD [64, 65, 66]",
    // Table 82, as for EXTI.
    "PWR: interrupts [], SVD [1]",
    // Section 7.4.2 and the SVD give 0, but a revision Y STM32F303RET6 on a
    // NUCLEO-F303RE reads VREFINTRDYF set straight out of reset.
    "PWR.CSR: reset 0x00000008/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Section 9.4.1: "Reset value: 0x0000 XX83 (where X is undefined)".
    "RCC.CR: reset 0x00000083/0xFFFF00FF, SVD 0x00000083/0xFFFFFFFF",
    // Section 9.4.9: "Reset value: 0x0000 0018", LSEDRV at 11.
    "RCC.BDCR: reset 0x00000018/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Section 9.4.10 and the SVD give 0x0C00_0000, but a revision Y
    // STM32F303RET6 on a NUCLEO-F303RE reads 0x0C80_0000 after power-on.
    "RCC.CSR: reset 0x0C800000/0xFFFFFFFF, SVD 0x0C000000/0xFFFFFFFF",
    // Table 82, as for EXTI.
    "RTC: interrupts [], SVD [3, 41]",
    // RM0316 rev 10 section 27.2: "16 backup registers".
    "RTC: SVD has BKP16R at 0x90",
    "RTC: SVD has BKP17R at 0x94",
    "RTC: SVD has BKP18R at 0x98",
    "RTC: SVD has BKP19R at 0x9C",
    "RTC: SVD has BKP20R at 0xA0",
    "RTC: SVD has BKP21R at 0xA4",
    "RTC: SVD has BKP22R at 0xA8",
    "RTC: SVD has BKP23R at 0xAC",
    "RTC: SVD has BKP24R at 0xB0",
    "RTC: SVD has BKP25R at 0xB4",
    "RTC: SVD has BKP26R at 0xB8",
    "RTC: SVD has BKP27R at 0xBC",
    "RTC: SVD has BKP28R at 0xC0",
    "RTC: SVD has BKP29R at 0xC4",
    "RTC: SVD has BKP30R at 0xC8",
    "RTC: SVD has BKP31R at 0xCC",
    // Table 170: SPI1 and SPI4 have no I2S, and a revision Y STM32F303RET6 on a
    // NUCLEO-F303RE reads their SPIx_I2SCFGR and SPIx_I2SPR as 0 and ignores
    // writes to them.
    "SPI1: SVD has I2SCFGR at 0x1C",
    "SPI1: SVD has I2SPR at 0x20",
    // Section 30.9.9, as for I2S2ext.
    "SPI2.I2SPR: reset 0x00000002/0xFFFFFFFF, SVD 0x00000010/0xFFFFFFFF",
    "SPI3.I2SPR: reset 0x00000002/0xFFFFFFFF, SVD 0x00000010/0xFFFFFFFF",
    "SPI4: SVD has I2SCFGR at 0x1C",
    "SPI4: SVD has I2SPR at 0x20",
    "SYSCFG: size None, SVD Some(400)",
    "SYSCFG: interrupts [81], SVD [64, 65, 66]",
    // Section 12.1.1: "Reset value: 0x7C00 000X", FPU_IE[4:0] set.
    "SYSCFG.CFGR1: reset 0x7C000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    // RM0316 rev 10 table 82: vector 27 is TIM1_CC, which the SVD gives TIM20.
    // Section 20.4.23: OR is at 0x50 in TIM1, TIM8 and TIM20, not 0x60.
    "TIM1: interrupts [24, 25, 26, 27], SVD [24, 25, 26]",
    // Section 20.4.14, and a revision Y STM32F303RET6 on a NUCLEO-F303RE reads
    // 0xFFFF in TIM1's and TIM8's ARR.
    "TIM1.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM1.OR: not in the SVD",
    "TIM1: SVD has OR at 0x60",
    // Sections 23.5.12 and 23.6.11, and a revision Y STM32F303RET6 on a
    // NUCLEO-F303RE reads 0xFFFF in each ARR.
    "TIM15: interrupts [24], SVD []",
    "TIM15.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM16: interrupts [25], SVD []",
    "TIM16.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM17: interrupts [26], SVD []",
    "TIM17.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Section 21.4.15 gives 0xFFFF_FFFF, and a revision Y STM32F303RET6 on a
    // NUCLEO-F303RE reads that in TIM2's ARR, and 0xFFFF in TIM3's and TIM4's.
    "TIM2.ARR: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM20: interrupts [77, 78, 79, 80], SVD [27, 77, 78, 79, 80]",
    "TIM20.OR: not in the SVD",
    "TIM20: SVD has OR at 0x60",
    "TIM3.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM4.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Section 22.4.8, and a revision Y STM32F303RET6 on a NUCLEO-F303RE reads
    // 0xFFFF in both.
    "TIM6.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM7.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM8.ARR: reset 0x0000FFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM8.OR: not in the SVD",
    "TIM8: SVD has OR at 0x60",
    "TSC: interrupts [8], SVD []",
    "USB: interrupts [19, 20, 42, 74, 75, 76], SVD [42, 74, 75]",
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
    microsim_stm32::model(Family::F3, &peripheral.kind).is_some()
}

/// DocID026415 rev 5 table 19, with VDDA without the DAC and the operational
/// amplifiers.
#[test]
fn the_supplies_are_in_the_ranges_of_table_19() {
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
        ("VDD", Some(2000), None, Some(3600)),
        ("VDDA", Some(2000), None, Some(3600)),
    ];
    assert_eq!(ranges, given);
}
