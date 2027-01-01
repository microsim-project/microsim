//! What the STM32U585 has of its own, and the STM32U575 with it. The tests of
//! the STM32U545 cover what they share with that. RM0456 rev 7 and DS13086 rev
//! 10.

use microsim_core::peripheral::Size;
use microsim_core::{ComponentFault, Fault, PeripheralFault};

use super::*;
use crate::rcc::u5::tests::of;

mod errata;

/// Each package, the letters of the parts in it, and its GPIOs.
const PACKAGES: [(&str, &str, usize); 15] = [
    ("LQFP48", "C_T", 37),
    ("LQFP48_SMPS", "C_TQ", 33),
    ("UFQFPN48", "C_U", 37),
    ("UFQFPN48_SMPS", "C_UQ", 33),
    ("LQFP64", "R_T", 51),
    ("LQFP64_SMPS", "R_TQ", 47),
    ("WLCSP90_SMPS", "O_YQ", 69),
    ("LQFP100", "V_T", 82),
    ("LQFP100_SMPS", "V_TQ", 79),
    ("UFBGA132", "Q_I", 110),
    ("UFBGA132_SMPS", "Q_IQ", 106),
    ("LQFP144", "Z_T", 114),
    ("LQFP144_SMPS", "Z_TQ", 111),
    ("UFBGA169", "A_I", 136),
    ("UFBGA169_SMPS", "A_IQ", 133),
];

fn chip(revision: &str) -> Standalone {
    of(Config::new(device()).revision(revision).unwrap().skip_start_up())
}

/// Table 2 of DS13086 rev 10 and DS13737 rev 10: the packages with their GPIOs,
/// 2 Mbytes of flash in the STM32U585, and 1 or 2 in the STM32U575.
#[test]
fn each_part_has_its_package() {
    let [u575, u585] = [crate::u5::stm32u575(), crate::u5::stm32u585()].map(Result::unwrap);
    assert_eq!(u575.packages, u585.packages);
    assert_eq!(u585.packages.len(), PACKAGES.len());
    let mut count = 0;
    for (package, letters, gpios) in PACKAGES {
        let name = |chip, flash| format!("{chip}{}", letters.replace('_', flash));
        for (part, mbytes) in [
            (crate::stm32u575::part(&name("STM32U575", "G")), 1),
            (crate::stm32u575::part(&name("STM32U575", "I")), 2),
            (part(&name("STM32U585", "I")), 2),
        ] {
            let part = part.unwrap();
            assert_eq!((part.package.as_str(), part.flash.1), (package, mbytes << 20));
            let is_gpio = |pad: &&String| pad.starts_with('P') && pad.as_str() != "NRST";
            assert_eq!(part.pins.iter().filter(is_gpio).count(), gpios, "{package}");
            count += 1;
        }
    }
    assert_eq!(count, u575.parts.len() + u585.parts.len());
}

/// RM0456 rev 7 table 45: SRAM1 of 192 Kbytes, SRAM2 of 64, SRAM3 of 512 and
/// SRAM4 of 16.
#[test]
fn the_chip_has_four_srams() {
    for chip in [device(), crate::stm32u575::device()] {
        assert_eq!(chip.ram, (0x2000_0000, 0x3_0000));
        assert_eq!(chip.sram2, Some((0x2003_0000, 0x1_0000)));
        assert_eq!(chip.sram3, Some((0x2004_0000, 0x8_0000)));
        assert_eq!(chip.sram4, Some((0x2800_0000, 0x4000)));
    }
}

/// RM0456 rev 7 section 75.12.4: DEV_ID is 0x482 for the STM32U575 and
/// STM32U585, and REV_ID 0x2001 for revision X, 0x3001 for W and 0x3007 for U.
/// A chip is of revision U by default.
#[test]
fn idcode_gives_the_device_and_its_revision() {
    for (revision, rev_id) in [("X", 0x2001), ("W", 0x3001), ("U", 0x3007)] {
        let idcode = chip(revision).read(0xE004_4000, Size::Word);
        assert_eq!(idcode, Ok(rev_id << 16 | 0x6482), "{revision}");
    }
    let mut mcu = of(Config::new(device()).skip_start_up());
    assert_eq!(mcu.read(0xE004_4000, Size::Word), Ok(0x3007_6482));
}

/// RM0456 rev 7 chapter 29: the pins of both OCTOSPIs are those of OCTOSPIM, so
/// one that were on would reach nothing.
#[test]
fn an_octospi_without_its_manager_is_refused() {
    let ahb2enr2 = 0x4602_0C90;
    for (name, clock) in [("OCTOSPI1", 1 << 4), ("OCTOSPI2", 1 << 8)] {
        let mut mcu = chip("U");
        mcu.write(ahb2enr2, Size::Word, clock).unwrap();
        let base = device().peripheral(name).unwrap().base;
        mcu.write(base, Size::Word, 0).unwrap();
        let fault = mcu.write(base, Size::Word, 1).unwrap_err().to_string();
        assert!(fault.contains("OCTOSPIM"), "{fault}");
    }
}

/// RM0456 rev 7 tables 137 and 139: 90 and 91 are UCPD1's requests, and 50 to
/// 52 are triggers of the DMA2D. Neither has a model.
#[test]
fn what_peripherals_without_a_model_give_the_gpdma_is_refused() {
    let gpdma1 = 0x4002_0000;
    let swreq = 1 << 9;
    for (tr2, what) in [
        (90, "a DMA request that is reserved or has no model (REQSEL)"),
        (91, "a DMA request that is reserved or has no model (REQSEL)"),
        (swreq | 50 << 16 | 1 << 24, "a trigger that is reserved or has no model (TRIGSEL)"),
        (swreq | 52 << 16 | 1 << 24, "a trigger that is reserved or has no model (TRIGSEL)"),
    ] {
        let mut mcu = chip("U");
        let enr = mcu.read(0x4602_0C88, Size::Word).unwrap();
        mcu.write(0x4602_0C88, Size::Word, enr | 1).unwrap();
        for (offset, value) in [(0x94, tr2), (0x98, 4), (0x9C, 0x2000_0000), (0xA0, 0x2000_0100)] {
            mcu.write(gpdma1 + offset, Size::Word, value).unwrap();
        }
        let fault = mcu.write(gpdma1 + 0x64, Size::Word, 1).unwrap_err().to_string();
        assert!(fault.contains(what), "{fault}");
    }
}

/// What has no model stops the run, and is named.
#[test]
fn a_peripheral_without_a_model_faults_by_name() {
    for name in ["OCTOSPIM", "DMA2D", "FMC", "OTG_FS", "UCPD1", "TSC"] {
        let base = device().peripheral(name).unwrap().base;
        let mut mcu = chip("U");
        for result in [mcu.read(base, Size::Word).map(|_| ()), mcu.write(base, Size::Word, 0)] {
            let Err(Fault::Component { fault, .. }) = result else { panic!("{name}") };
            let ComponentFault::Peripheral { peripheral, fault } = fault else {
                panic!("{fault:?}")
            };
            assert_eq!(peripheral, name);
            assert!(
                matches!(fault, PeripheralFault::NoModel { register: Some(_), .. }),
                "{fault:?}"
            );
        }
    }
}
