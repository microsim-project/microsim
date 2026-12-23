//! The STM32G071's description against ST's SVD of it, the witness. Every
//! difference is a mistake in one of the two, and is listed here with the
//! section of RM0444 rev 6 or DS12232 rev 5 that decides which.
//!
//! The kind files are drafts from the SVD, unchecked until a model uses
//! them, so the differences are the chip file's.

use std::path::Path;

use microsim_desc::{Chip, Reset};
use microsim_stm32::Family;

/// The G071's description, as the crate's files give it.
fn description() -> Chip {
    microsim_stm32::g0::stm32g071().unwrap_or_else(|error| panic!("{error}"))
}

/// ST's SVD of the G071. Panics, saying how to fetch it, if the submodule is
/// missing: a test that skips would pass without checking anything.
fn svd() -> microsim_svd::Device {
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../resources/stm/stm32g0/svd/STM32G071.svd");
    let xml = std::fs::read_to_string(&path).unwrap_or_else(|error| {
        panic!(
            "cannot read {}: {error}. Fetch it with `git submodule update --init resources`",
            path.display()
        )
    });
    microsim_svd::parse(&xml).unwrap()
}

/// The SVD's name for a peripheral, where it differs from RM0444's.
fn svd_name(name: &str) -> &str {
    match name {
        "CEC" => "HDMI_CEC",
        "LPUART1" => "LPUART",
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
    // RM0444 rev 6 table 1: the G071 has no DMA2.
    "DMA2: only in the SVD",
    // RM0444 rev 6 table 61: CEC is vector 30, which the SVD gives CRC.
    "CEC: interrupts [30], SVD []",
    // RM0444 rev 6 table 6: SYSCFG, VREFBUF and COMP share a 1 KB block, so
    // the description gives none of them one.
    "COMP: size None, SVD Some(200)",
    "CRC: interrupts [], SVD [30]",
    // RM0444 rev 6 table 61: vector 17 is TIM6/DAC/LPTIM1, 18 TIM7/LPTIM2,
    // 11 DMA1_Channel4_5_6_7/DMAMUX/DMA2, 2 RTC/TAMP, 8 UCPD1/UCPD2/USB and
    // 29 USART3/USART4/USART5/USART6/LPUART1. The SVD gives a shared vector
    // to one peripheral.
    "DAC: interrupts [17], SVD []",
    // RM0444 rev 6 section 40.10.1 and ES0418 rev 6 table 2: DEV_ID 0x460,
    // bits 15:12 0b0110 and revision X's REV_ID 0x2003. The SVD gives 0.
    "DBG.IDCODE: reset 0x20036460/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "DMAMUX: interrupts [11], SVD []",
    // RM0444 rev 6 table 61: PVD/PVM is EXTI line 16 and ADC/COMP takes EXTI
    // lines 17 and 18, configurable lines (table 65).
    "EXTI: interrupts [1, 5, 6, 7, 12], SVD [5, 6, 7]",
    // RM0444 rev 6 section 13.5.13: EMR1 is at 0x84. The SVD makes it an
    // alternate of IMR1, at 0x80.
    "EXTI.EMR1: not in the SVD",
    // RM0444 rev 6 section 13.5.14: IMR2 resets to "0x0x0000 001B". A revision
    // B chip reads 0x0000_0003, which the description follows.
    "EXTI.IMR2: reset 0x00000003/0xFFFFFFFF, SVD 0xFFFFFFFF/0xFFFFFFFF",
    // RM0444 rev 6 section 13.5.16 has no EXTI registers past EMR2. A revision
    // B chip has HWCFGR1 to HWCFGR6, VERR, IPIDR and SIDR with the SVD's
    // values, but they are not described, as no document gives their fields.
    "EXTI: SVD has HWCFGR7 at 0x3D8",
    "EXTI: SVD has HWCFGR6 at 0x3DC",
    "EXTI: SVD has HWCFGR5 at 0x3E0",
    "EXTI: SVD has HWCFGR4 at 0x3E4",
    "EXTI: SVD has HWCFGR3 at 0x3E8",
    "EXTI: SVD has HWCFGR2 at 0x3EC",
    "EXTI: SVD has HWCFGR1 at 0x3F0",
    "EXTI: SVD has VERR at 0x3F4",
    "EXTI: SVD has IPIDR at 0x3F8",
    "EXTI: SVD has SIDR at 0x3FC",
    // RM0444 rev 6 section 3.7.1: FLASH_ACR resets to 0x0004_0600, with
    // DBG_SWEN set, and EMPTY as the flash is. Section 3.7.4: SR resets to
    // 0x000X_0000, with BSY1, BSY2 and CFGBSY in the undefined digit.
    "FLASH.ACR: reset 0x00040600/0xFFFEFFFF, SVD 0x00000600/0xFFFFFFFF",
    "FLASH.SR: reset 0x00000000/0xFFF0FFFF, SVD 0x00000000/0xFFFFFFFF",
    // RM0444 rev 6 sections 3.7.8 to 3.7.14 and 3.7.21: the bits loaded from
    // the option bytes. The SVD gives 0xF000_0000.
    "FLASH.OPTR: reset 0xC0800000/0xC0800000, SVD 0xF0000000/0xFFFFFFFF",
    "FLASH.PCROP1ASR: reset 0x00000000/0xFFFFFE00, SVD 0xF0000000/0xFFFFFFFF",
    "FLASH.PCROP1AER: reset 0x00000000/0x7FFFFE00, SVD 0xF0000000/0xFFFFFFFF",
    "FLASH.WRP1AR: reset 0x00000000/0xFF00FF00, SVD 0xF0000000/0xFFFFFFFF",
    "FLASH.WRP1BR: reset 0x00000000/0xFF80FF80, SVD 0xF0000000/0xFFFFFFFF",
    "FLASH.PCROP1BSR: reset 0x00000000/0xFFFFFE00, SVD 0xF0000000/0xFFFFFFFF",
    "FLASH.PCROP1BER: reset 0x00000000/0xFFFFFE00, SVD 0xF0000000/0xFFFFFFFF",
    "FLASH.SECR: reset 0x00000000/0xFFFEFF00, SVD 0xF0000000/0xFFFFFFFF",
    // RM0444 rev 6 section 3.7.7: ECCR2 "applies to bank 2 of dual-bank
    // devices".
    "FLASH: SVD has ECCR2 at 0x1C",
    // RM0444 rev 6 section 7.5.5: IDR resets to 0x0000_XXXX, its low half the
    // pins' levels. The SVD gives 0.
    "GPIOA.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOB.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOC.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOD.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    "GPIOF.IDR: reset 0x00000000/0xFFFF0000, SVD 0x00000000/0xFFFFFFFF",
    // RM0444 rev 6 section 28.4 has no IWDG registers past WINR.
    "IWDG: SVD has HWCFGR at 0x3F0",
    "IWDG: SVD has VERR at 0x3F4",
    "IWDG: SVD has IPIDR at 0x3F8",
    "IWDG: SVD has SIDR at 0x3FC",
    "LPTIM1: interrupts [17], SVD []",
    "LPTIM2: interrupts [18], SVD []",
    "LPUART1: interrupts [29], SVD []",
    // RM0444 rev 6 sections 34.7.7 and 34.7.8: ISR resets to 0x0080_00C0 with
    // the FIFO on and to 0x0000_00C0 with it off, so TXFE is undefined.
    "LPUART1.ISR: reset 0x000000C0/0xFF7FFFFF, SVD 0x000000C0/0xFFFFFFFF",
    // RM0444 rev 6 section 34.7.13 has no LPUART registers past PRESC.
    "LPUART1: SVD has HWCFGR2 at 0x3EC",
    "LPUART1: SVD has HWCFGR1 at 0x3F0",
    "LPUART1: SVD has VERR at 0x3F4",
    "LPUART1: SVD has IPIDR at 0x3F8",
    "LPUART1: SVD has SIDR at 0x3FC",
    // RM0444 rev 6 table 61: the PVD reaches vector 1 through EXTI.
    "PWR: interrupts [], SVD [1]",
    // RM0444 rev 6 section 4.4.1: CR1 resets to 0x208, with FPD_STOP set.
    "PWR.CR1: reset 0x00000208/0xFFFFFFFF, SVD 0x00000200/0xFFFFFFFF",
    // RM0444 rev 6 section 4.4.6 gives X for the flags of SR2, which "reflect
    // the actual status".
    "PWR.SR2: reset 0x00000000/0xFFFF607F, SVD 0x00000000/0xFFFFFFFF",
    // RM0444 rev 6 sections 4.4.16 and 4.4.17: PUCRE and PDCRE are the
    // STM32G0B1's and G0C1's only.
    "PWR: SVD has PUCRE at 0x40",
    "PWR: SVD has PDCRE at 0x44",
    // RM0444 rev 6 section 5.4.19: APBSMENR1's bits of peripherals the chip
    // lacks reset to 0. Table 1 gives the G071 none of TIM4, LPUART2,
    // USART5, USART6, FDCAN, USB, SPI3, CRS and I2C3.
    "RCC.APBSMENR1: reset 0xFF7E4C33/0xFFFFFFFF, SVD 0xFFFFFFB7/0xFFFFFFFF",
    // RM0444 rev 6 section 5.4.5: RCC_CRRCR "applies to STM32G0B1xx and
    // STM32G0C1xx only".
    "RCC: SVD has RCC_CRRCR at 0x14",
    // RM0444 rev 6 section 30.6 has no RTC registers past SCR.
    "RTC: SVD has HWCFGR at 0x3F0",
    "RTC: SVD has VERR at 0x3F4",
    "RTC: SVD has IPIDR at 0x3F8",
    "RTC: SVD has SIDR at 0x3FC",
    // RM0444 rev 6 sections 35.9.2 and 35.9.9: CR2 resets to 0x0700 and
    // I2SPR to 0x0002. The SVD gives 0.
    "SPI1.CR2: reset 0x00000700/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    "SPI1.I2SPR: reset 0x00000002/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    // RM0444 rev 6 section 35.9 has no SPI registers past I2SPR.
    "SPI1: SVD has HWCFGR at 0x3F0",
    "SPI1: SVD has VERR at 0x3F4",
    "SPI1: SVD has IPIDR at 0x3F8",
    "SPI1: SVD has SIDR at 0x3FC",
    "SPI2.CR2: reset 0x00000700/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    // RM0444 rev 6 table 205: SPI2 has I2S on the STM32G0B1 and G0C1 only. A
    // revision B STM32G071's SPI2 reads I2SCFGR and I2SPR as 0 and ignores
    // writes to them.
    "SPI2: SVD has I2SCFGR at 0x1C",
    "SPI2: SVD has I2SPR at 0x20",
    "SPI2: SVD has HWCFGR at 0x3F0",
    "SPI2: SVD has VERR at 0x3F4",
    "SPI2: SVD has IPIDR at 0x3F8",
    "SPI2: SVD has SIDR at 0x3FC",
    "SYSCFG: size None, SVD Some(100)",
    // RM0444 rev 6 section 8.1.1: MEM_MODE resets to the boot mode.
    "SYSCFG.CFGR1: reset 0x00000000/0xFFFFFFF0, SVD 0x00000000/0xFFFFFFFF",
    // Section 8.1.4: ITLINE1 at offset 0x84, which the SVD leaves out.
    "SYSCFG.ITLINE1: not in the SVD",
    "TAMP: interrupts [2], SVD []",
    // RM0444 rev 6 section 31.6 has no TAMP registers past BKP4R.
    "TAMP: SVD has HWCFGR2 at 0x3EC",
    "TAMP: SVD has HWCFGR1 at 0x3F0",
    "TAMP: SVD has VERR at 0x3F4",
    "TAMP: SVD has IPIDR at 0x3F8",
    "TAMP: SVD has SIDR at 0x3FC",
    // RM0444 rev 6 section 21.4.14: ARR resets to 0xFFFF. The SVD gives 0.
    "TIM1.ARR: reset 0x0000FFFF/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    // RM0444 rev 6 section 21.4.29: TIM1 has TISEL at 0x68.
    "TIM1.TISEL: not in the SVD",
    // RM0444 rev 6 section 24.4.10: ARR resets to 0xFFFF. The SVD gives 0.
    "TIM14.ARR: reset 0x0000FFFF/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    // RM0444 rev 6 sections 25.6.11, 25.6.17 and 25.6.19: ARR resets to
    // 0xFFFF and AF1 to 1. The SVD gives 0 for both.
    "TIM16.ARR: reset 0x0000FFFF/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM16.AF1: reset 0x00000001/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM17.ARR: reset 0x0000FFFF/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM17.AF1: reset 0x00000001/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // RM0444 rev 6 table 61: vector 16 is TIM3's.
    "TIM2: interrupts [15], SVD [15, 16]",
    // RM0444 rev 6 section 22.4.15: ARR resets to 0xFFFF_FFFF. The SVD gives 0.
    "TIM2.ARR: reset 0xFFFFFFFF/0xFFFFFFFF, SVD 0x00000000/0xFFFFFFFF",
    // Table 61, as for TIM2.
    "TIM3: interrupts [16], SVD []",
    // RM0444 rev 6 section 22.4.15 gives ARR the reset value 0xFFFF_FFFF,
    // TIM2's, and table 125 gives ARR[31:16] to TIM2 only. TIM3's counter is
    // 16 bits (section 22.2). The SVD gives 0.
    "TIM3.ARR: reset 0x0000FFFF/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    // RM0444 rev 6 section 23.4.8: ARR resets to 0xFFFF. The SVD gives 0.
    "TIM6.ARR: reset 0x0000FFFF/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    "TIM7.ARR: reset 0x0000FFFF/0x0000FFFF, SVD 0x00000000/0xFFFFFFFF",
    "UCPD2: interrupts [8], SVD []",
    // RM0444 rev 6 sections 33.8.9 and 33.8.10: ISR resets to 0x0X80_00C0
    // with the FIFO on and to 0x0000_00C0 with it off, so the bits on which
    // they differ are undefined.
    "USART1.ISR: reset 0x000000C0/0xF07FFFFF, SVD 0x000000C0/0xFFFFFFFF",
    "USART2.ISR: reset 0x000000C0/0xF07FFFFF, SVD 0x000000C0/0xFFFFFFFF",
    "USART3.ISR: reset 0x000000C0/0xF07FFFFF, SVD 0x000000C0/0xFFFFFFFF",
    "USART4: interrupts [29], SVD []",
    "USART4.ISR: reset 0x000000C0/0xF07FFFFF, SVD 0x000000C0/0xFFFFFFFF",
    "VREFBUF: size None, SVD Some(8)",
];

/// The peripherals whose registers are 16 bits, which the SVD gives 32.
///
/// RM0444 rev 6 table 209 maps SPI's registers as 16 bits, table 126 those of
/// TIM6 and TIM7 but CNT, and table 128 TIM14's but CCMR1 and CNT. Tables
/// 121, 125, 132 and 134 map most of those of TIM1, TIM2, TIM3, TIM15, TIM16
/// and TIM17 as 16 bits.
const SIXTEEN_BITS: &[&str] =
    &["SPI1", "SPI2", "TIM1", "TIM14", "TIM15", "TIM16", "TIM17", "TIM2", "TIM3", "TIM6", "TIM7"];

/// Whether `difference` is only that the SVD gives a register of
/// [`SIXTEEN_BITS`] 32 bits: its width, or a reset value whose 16 bits agree.
fn only_the_width(difference: &str) -> bool {
    let Some((register, what)) = difference.split_once(": ") else { return false };
    let Some((peripheral, _)) = register.split_once('.') else { return false };
    if !SIXTEEN_BITS.contains(&peripheral) {
        return false;
    }
    let reset = what
        .strip_prefix("reset ")
        .and_then(|what| what.split_once("/0x0000FFFF, SVD "))
        .is_some_and(|(ours, theirs)| theirs == format!("{ours}/0xFFFFFFFF"));
    what == "16 bits, SVD 32" || reset
}

#[test]
fn the_description_differs_from_the_svd_only_where_the_manual_says_so() {
    let mut differences = differences(&description(), &svd());
    differences.retain(|difference| !only_the_width(difference));
    assert_eq!(differences, DIFFERENCES);
}

/// The EXTI's lines are those of its hardware configuration registers, which
/// only the SVD has: HWCFGR5 and 6 the lines with a CPU event, and HWCFGR2 the
/// configurable ones.
///
/// RM0444 rev 6 sections 13.5.1 and 13.5.12 to 13.5.15.
#[test]
fn the_exti_has_the_lines_of_its_hardware_configuration() {
    let (chip, svd) = (description(), svd());
    let ours = chip.peripherals.iter().find(|p| p.name == "EXTI").unwrap();
    let theirs = svd.peripherals.iter().find(|p| p.name == "EXTI").unwrap();
    for (register, configuration) in [
        ("RTSR1", "HWCFGR2"),
        ("FTSR1", "HWCFGR2"),
        ("SWIER1", "HWCFGR2"),
        ("RPR1", "HWCFGR2"),
        ("FPR1", "HWCFGR2"),
        ("IMR1", "HWCFGR5"),
        ("IMR2", "HWCFGR6"),
    ] {
        let bits = ours.registers.iter().find(|r| r.name == register).unwrap().bits;
        let theirs = theirs.registers.iter().find(|r| r.name == configuration).unwrap();
        assert_eq!(bits, Some(theirs.reset_value), "{register}");
    }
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
    assert_eq!(
        unchecked,
        [
            // PM0223 is not at hand to give VTOR and the multiplier.
            "core",
            // RM0444 rev 6 sections 34.7.7 and 34.7.8 give two reset values.
            "register LPUART1.ISR",
            // RM0444 rev 6 sections 33.8.9 and 33.8.10 give two reset values.
            "register USART1.ISR",
            // RM0444 rev 6 table 184 gives full USARTs a prescaler, but
            // section 33.8.14 does not say whether basic ones have the
            // register.
            "register USART1.PRESC",
            "register USART2.ISR",
            "register USART2.PRESC",
            "register USART3.ISR",
            "register USART3.PRESC",
            "register USART4.ISR",
            "register USART4.PRESC",
        ]
    );
}

/// Whether an unchecked register belongs to a peripheral that Microsim
/// models. Others' registers only name the register in a fault.
fn modelled(chip: &Chip, entry: &str) -> bool {
    let (name, _) = entry["register ".len()..].split_once('.').unwrap();
    let peripheral = chip.peripherals.iter().find(|peripheral| peripheral.name == name).unwrap();
    microsim_stm32::model(Family::G0, &peripheral.kind).is_some()
}
