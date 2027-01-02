//! What the STM32U595 has of its own, and the STM32U5A5 with it. The tests of
//! the STM32U545 and STM32U585 cover what they share with those. RM0456 rev 7
//! and DS13633 rev 3.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::{ComponentFault, Fault, PeripheralFault};

use super::*;
use crate::rcc::u5::tests::of;

/// RM0456 rev 7 table 6.
const RCC: u32 = 0x4602_0C00;
const RCC_CFGR2: u32 = RCC + 0x20;
const SYSCFG: u32 = 0x4600_0400;

/// Each package, the letters of the parts in it, and its GPIOs.
const PACKAGES: [(&str, &str, usize); 11] = [
    ("LQFP64", "R_T", 51),
    ("LQFP64_SMPS", "R_TQ", 47),
    ("LQFP100", "V_T", 82),
    ("LQFP100_SMPS", "V_TQ", 79),
    ("UFBGA132", "Q_I", 110),
    ("UFBGA132_SMPS", "Q_IQ", 106),
    ("LQFP144", "Z_T", 114),
    ("LQFP144_SMPS", "Z_TQ", 111),
    ("WLCSP150_SMPS", "Z_YQ", 115),
    ("TFBGA169", "A_H", 136),
    ("TFBGA169_SMPS", "A_HQ", 133),
];

fn chip(revision: &str) -> Standalone {
    of(Config::new(device()).revision(revision).unwrap().skip_start_up())
}

/// Table 2 of DS13633 rev 3 and DS13543 rev 3: the packages with their GPIOs,
/// and 2 or 4 Mbytes of flash.
#[test]
fn each_part_has_its_package() {
    let [u595, u5a5] = [crate::u5::stm32u595(), crate::u5::stm32u5a5()].map(Result::unwrap);
    assert_eq!(u595.packages, u5a5.packages);
    assert_eq!(u5a5.packages.len(), PACKAGES.len());
    for (package, letters, gpios) in PACKAGES {
        let part = part(&format!("STM32U595{}", letters.replace('_', "J"))).unwrap();
        assert_eq!((part.package.as_str(), part.flash.1), (package, 4 << 20));
        let is_gpio = |pad: &&String| pad.starts_with('P') && pad.as_str() != "NRST";
        assert_eq!(part.pins.iter().filter(is_gpio).count(), gpios, "{package}");
    }
    for (name, kbytes) in [("STM32U595ZITQ", 2048), (PART, 4096)] {
        let part: &'static Description = Box::leak(Box::new(part(name).unwrap()));
        let mut mcu = Standalone::new(Config::new(part)).unwrap();
        assert_eq!(mcu.read(0x0BFA_07A0, Size::Half), Ok(kbytes), "{name}");
    }
}

/// RM0456 rev 7 table 45: SRAM1 of 768 Kbytes, SRAM2 of 64, SRAM3 of 832, SRAM4
/// of 16 and SRAM5 of 832.
#[test]
fn the_chip_has_five_srams() {
    for chip in [device(), crate::stm32u5a5::device()] {
        assert_eq!(chip.ram, (0x2000_0000, 0xC_0000));
        assert_eq!(chip.sram2, Some((0x200C_0000, 0x1_0000)));
        assert_eq!(chip.sram3, Some((0x200D_0000, 0xD_0000)));
        assert_eq!(chip.sram4, Some((0x2800_0000, 0x4000)));
        assert_eq!(chip.sram5, Some((0x201A_0000, 0xD_0000)));
    }
}

/// RM0456 rev 7 section 75.12.4: DEV_ID is 0x481 for the STM32U59x and
/// STM32U5Ax, and REV_ID 0x3001 for revision X and 0x3003 for W, which is the
/// default.
#[test]
fn idcode_gives_the_device_and_its_revision() {
    for (revision, rev_id) in [("X", 0x3001), ("W", 0x3003)] {
        let idcode = chip(revision).read(0xE004_4000, Size::Word);
        assert_eq!(idcode, Ok(rev_id << 16 | 0x6481), "{revision}");
    }
    let mut mcu = of(Config::new(device()).skip_start_up());
    assert_eq!(mcu.read(0xE004_4000, Size::Word), Ok(0x3003_6481));
}

/// What has no model stops the run, and is named.
#[test]
fn a_peripheral_without_a_model_faults_by_name() {
    for name in ["UCPD1", "TSC"] {
        let base = device().peripheral(name).unwrap().base;
        let Err(Fault::Component { fault, .. }) = chip("W").read(base, Size::Word) else {
            panic!("{name}")
        };
        let ComponentFault::Peripheral { peripheral, fault } = fault else { panic!("{fault:?}") };
        assert_eq!(peripheral, name);
        assert!(matches!(fault, PeripheralFault::NoModel { register: Some(_), .. }), "{fault:?}");
    }
}

/// RM0456 rev 7 table 139: TIM3_TRGO to TIM5_TRGO are the triggers 44 to 46,
/// the LTDC's line 47, and the DMA2D's 50 to 52, which have no model. All are
/// "Only available on STM32U59x/5Ax/5Fx/5Gx".
#[test]
fn the_gpdma_has_the_triggers_of_tim3_to_tim5() {
    const GPDMA1: u32 = 0x4002_0000;
    for (device, trigger, is_there) in [
        (device(), 44, true),
        (device(), 45, true),
        (device(), 46, true),
        (device(), 47, false),
        (crate::stm32u599::device(), 47, true),
        (device(), 50, false),
        (crate::stm32u585::device(), 44, false),
    ] {
        let mut mcu = of(Config::new(device).skip_start_up());
        let enabled = mcu.read(RCC + 0x88, Size::Word).unwrap();
        mcu.write(RCC + 0x88, Size::Word, enabled | 1).unwrap();
        // SWREQ, and the rising edge of the trigger.
        let tr2 = 1 << 9 | trigger << 16 | 1 << 24;
        for (offset, value) in [(0x94, tr2), (0x98, 4), (0x9C, 0x2000_0000), (0xA0, 0x2000_0100)] {
            mcu.write(GPDMA1 + offset, Size::Word, value).unwrap();
        }
        let enabled = mcu.write(GPDMA1 + 0x64, Size::Word, 1);
        assert_eq!(enabled.is_ok(), is_there, "{trigger}: {enabled:?}");
    }
}

/// RM0456 rev 7 section 11.8.7: DPRE is 0b110 after a reset, and "must be kept
/// at reset value" without the DSI. The STM32U585 has it at 0.
#[test]
fn dpre_keeps_its_reset_value() {
    let mut mcu = chip("W");
    assert_eq!(mcu.read(RCC_CFGR2, Size::Word), Ok(0x6000));
    mcu.write(RCC_CFGR2, Size::Word, 0x6000 | 0b1000).unwrap();
    assert_eq!(mcu.read(RCC_CFGR2, Size::Word), Ok(0x6008));
    for value in [0, 0x5000] {
        let error = mcu.write(RCC_CFGR2, Size::Word, value).unwrap_err().to_string();
        assert!(error.contains("reserved bit"), "{error}");
    }
    mcu.reset(Reset::Software).unwrap();
    assert_eq!(mcu.read(RCC_CFGR2, Size::Word), Ok(0x6000));
    let mut mcu = of(Config::new(crate::stm32u585::device()).skip_start_up());
    assert_eq!(mcu.read(RCC_CFGR2, Size::Word), Ok(0));
}

/// RM0456 rev 7 sections 15.3.2, 15.3.8 and 15.3.10: the reset values, with a
/// third compensation cell, for the HSPI, whose ENDCAP has no model.
#[test]
fn syscfg_has_a_third_cell() {
    let mut mcu = chip("W");
    mcu.write(RCC + 0xA8, Size::Word, 1 << 1).unwrap();
    for (offset, value) in [(0x04, 1 << 28), (0x1C, 0x2A), (0x24, 0x78_7878)] {
        assert_eq!(mcu.read(SYSCFG + offset, Size::Word), Ok(value), "{offset:#x}");
    }
    mcu.write(SYSCFG + 0x24, Size::Word, 0x12_3456).unwrap();
    assert_eq!(mcu.read(SYSCFG + 0x24, Size::Word), Ok(0x12_3456));
    for (offset, value) in
        [(0x04, 0), (0x04, 1 << 28 | 1 << 24), (0x1C, 0x3A), (0x24, 1 << 24), (0x1C, 0x6A)]
    {
        assert!(mcu.write(SYSCFG + offset, Size::Word, value).is_err(), "{offset:#x} {value:#x}");
    }
}

/// RM0456 rev 7 section 11.8.29: RCC_AHB1ENR's reset value has DCACHE2EN, which
/// is "reserved and keep at reset value" without DCACHE2.
#[test]
fn dcache2en_keeps_its_reset_value() {
    let mut mcu = chip("W");
    assert_eq!(mcu.read(RCC + 0x88, Size::Word), Ok(0xD020_0100));
    let error = mcu.write(RCC + 0x88, Size::Word, 0xD000_0100).unwrap_err().to_string();
    assert!(error.contains("DCACHE2EN"), "{error}");
}

/// RM0456 rev 7 section 75.12.4: DBG_I2C5_STOP and DBG_I2C6_STOP in
/// DBGMCU_APB1HFZR, bits 6 and 7. The STM32U585 has neither I2C.
#[test]
fn i2c5_and_i2c6_have_their_freeze_bits() {
    const APB1HFZR: u32 = 0xE004_4000 + 0x0C;
    let mut mcu = chip("X");
    mcu.write(APB1HFZR, Size::Word, 0xE2).unwrap();
    assert_eq!(mcu.read(APB1HFZR, Size::Word), Ok(0xE2));
    let mut mcu = Standalone::new(Config::new(crate::stm32u585::device())).unwrap();
    let error = mcu.write(APB1HFZR, Size::Word, 1 << 6).unwrap_err().to_string();
    assert!(error.contains("a reserved bit of DBGMCU_APB1HFZR"), "{error}");
}

/// RM0456 rev 7 section 11.8.47: USART6SEL, I2C5SEL and I2C6SEL in RCC_CCIPR2.
/// "If not present, consider this bitfield as reserved", as on the STM32U585.
#[test]
fn rcc_has_the_kernel_clocks_of_usart6_i2c5_and_i2c6() {
    const CCIPR2: u32 = 0x4602_0C00 + 0xE4;
    let mut mcu = chip("X");
    let mut other = Standalone::new(Config::new(crate::stm32u585::device())).unwrap();
    for field in [0b11 << 16, 0b11 << 24, 0b11 << 26] {
        mcu.write(CCIPR2, Size::Word, field).unwrap();
        assert_eq!(mcu.read(CCIPR2, Size::Word), Ok(field));
        assert!(other.write(CCIPR2, Size::Word, field).is_err());
    }
}

/// Table 2 of DS13633 rev 3 and DS13543 rev 3: no STM32U595 or STM32U5A5 has
/// the HSPI, and ST's SVDs have it for the STM32U599 and STM32U5A9 alone.
/// RM0456 rev 7 tables 6 and 262 have it for all of them, with its registers at
/// 0x420D_3400 and its memory at 0xA000_0000.
#[test]
fn the_chips_have_no_hspi() {
    for device in [device(), crate::stm32u5a5::device()] {
        let mut mcu = of(Config::new(device).skip_start_up());
        for addr in [0x420D_3400, 0xA000_0000] {
            assert!(mcu.read(addr, Size::Word).is_err(), "{addr:#x}");
        }
        // HSPI1EN in RCC_AHB2ENR2 (section 11.8.32).
        let ahb2enr2 = mcu.read(RCC + 0x90, Size::Word).unwrap();
        let error = mcu.write(RCC + 0x90, Size::Word, ahb2enr2 | 1 << 12).unwrap_err();
        assert!(error.to_string().contains("RCC"), "{error}");
    }
}
