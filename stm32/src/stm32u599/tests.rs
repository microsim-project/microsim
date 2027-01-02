//! What the STM32U599 has of its own, and the STM32U5A9 with it. The tests of
//! the STM32U595 cover the rest. RM0456 rev 7, DS13633 rev 3 and DS13543 rev 3.

use microsim_core::peripheral::{Reset, Size};
use microsim_core::{ComponentFault, Fault, PeripheralFault};

use super::*;
use crate::rcc::u5::tests::of;

/// RM0456 rev 7 table 6.
const RCC: u32 = 0x4602_0C00;
const RCC_AHB1ENR: u32 = RCC + 0x88;

/// Each package, the letters of the parts in it, and its GPIOs.
const PACKAGES: [(&str, &str, usize); 6] = [
    ("LQFP100", "V_T", 82),
    ("LQFP100_SMPS", "V_TQ", 79),
    ("LQFP144_SMPS", "Z_TQ", 111),
    ("WLCSP150_DSI_SMPS", "Z_YQ", 108),
    ("WLCSP208_DSI_SMPS", "B_YQ", 145),
    ("TFBGA216_DSI_SMPS", "N_HQ", 156),
];

/// The registers of each peripheral for graphics, in table 6, and its enable.
const GRAPHICS: [(&str, u32, u32, u32); 6] = [
    ("GFXMMU", 0x4002_C000, 0x88, 19),
    ("GPU2D", 0x4002_F000, 0x88, 20),
    ("DCACHE2", 0x4003_1800, 0x88, 21),
    ("LTDC", 0x4001_6808, 0xA4, 26),
    ("DSI", 0x4001_6C00, 0xA4, 27),
    ("HSPI1", 0x420D_3400, 0x90, 12),
];

fn chip() -> Standalone {
    of(Config::new(device()).skip_start_up())
}

/// Table 2 of DS13633 rev 3 and DS13543 rev 3: the packages with their GPIOs,
/// and 2 or 4 Mbytes of flash. The STM32U599B has 4 only, as has any STM32U5A9.
#[test]
fn each_part_has_its_package() {
    let [u599, u5a9] = [crate::u5::stm32u599(), crate::u5::stm32u5a9()].map(Result::unwrap);
    assert_eq!(u599.packages, u5a9.packages);
    assert_eq!(u5a9.packages.len(), PACKAGES.len());
    for (package, letters, gpios) in PACKAGES {
        let name = |chip: &str, size| format!("{chip}{}", letters.replace('_', size));
        for part in [part(&name("STM32U599", "J")), crate::stm32u5a9::part(&name("STM32U5A9", "J"))]
        {
            let part = part.unwrap();
            assert_eq!((part.package.as_str(), part.flash.1), (package, 4 << 20));
            let is_gpio = |pad: &&String| pad.starts_with('P');
            assert_eq!(part.pins.iter().filter(is_gpio).count(), gpios, "{package}");
        }
        let small = part(&name("STM32U599", "I")).ok().map(|part| part.flash.1);
        assert_eq!(small, (letters != "B_YQ").then_some(2 << 20), "{package}");
        assert!(crate::stm32u5a9::part(&name("STM32U5A9", "I")).is_err(), "{package}");
    }
}

/// Table 2 of DS13633 rev 3: the chip has the GPU2D, the GFXMMU, the LTDC, the
/// DSI and the HSPI, and an STM32U595 none of them. None has a model. Each has
/// the bit of sections 11.8.29, 11.8.32 and 11.8.36 that enables its clock.
#[test]
fn a_peripheral_for_graphics_faults_by_name() {
    for (name, address, enable, bit) in GRAPHICS {
        let mut mcu = chip();
        let enabled = mcu.read(RCC + enable, Size::Word).unwrap() | 1 << bit;
        mcu.write(RCC + enable, Size::Word, enabled).unwrap();
        assert_eq!(mcu.read(RCC + enable, Size::Word), Ok(enabled), "{name}");
        let Err(Fault::Component { fault, .. }) = mcu.read(address, Size::Word) else {
            panic!("{name}")
        };
        let ComponentFault::Peripheral { peripheral, fault } = fault else { panic!("{fault:?}") };
        assert_eq!(peripheral, name);
        assert!(matches!(fault, PeripheralFault::NoModel { .. }), "{fault:?}");

        let mut other = of(Config::new(crate::stm32u595::device()).skip_start_up());
        assert!(other.read(address, Size::Word).is_err());
        if name != "DCACHE2" {
            let enabled = other.read(RCC + enable, Size::Word).unwrap() | 1 << bit;
            assert!(other.write(RCC + enable, Size::Word, enabled).is_err(), "{name}");
        }
    }
}

/// RM0456 rev 7 section 11.8.29: DCACHE2EN is set after a reset, and the
/// software clears it.
#[test]
fn dcache2en_is_set_until_it_is_cleared() {
    let mut mcu = chip();
    assert_eq!(mcu.read(RCC_AHB1ENR, Size::Word), Ok(0xD020_0100));
    mcu.write(RCC_AHB1ENR, Size::Word, 0xD000_0100).unwrap();
    assert_eq!(mcu.read(RCC_AHB1ENR, Size::Word), Ok(0xD000_0100));
    mcu.reset(Reset::Software).unwrap();
    assert_eq!(mcu.read(RCC_AHB1ENR, Size::Word), Ok(0xD020_0100));
}

/// RM0456 rev 7 section 10.10.2: PWR_CR2 has DC2RAMPDS, GPRAMPDS and DSIRAMPDS
/// for the chip's SRAMs without a model. On an STM32U595 they are reserved.
#[test]
fn switching_off_the_srams_for_graphics_is_refused() {
    for (device, what) in
        [(device(), "graphic peripherals"), (crate::stm32u595::device(), "reserved bit")]
    {
        let mut mcu = of(Config::new(device).skip_start_up());
        let enabled = mcu.read(RCC + 0x94, Size::Word).unwrap();
        mcu.write(RCC + 0x94, Size::Word, enabled | 1 << 2).unwrap();
        for bit in [7, 24, 25] {
            let error = mcu.write(0x4602_0804, Size::Word, 1 << bit).unwrap_err().to_string();
            assert!(error.contains(what), "{error}");
        }
    }
}
