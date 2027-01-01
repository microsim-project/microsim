//! What the STM32U575 has of its own. The tests of the STM32U545 and STM32U585
//! cover what it shares with them. RM0456 rev 7 and DS13737 rev 10.

use microsim_core::peripheral::Size;
use microsim_core::{ComponentFault, Fault};

use super::*;
use crate::adc::u5::tests::what;
use crate::rcc::u5::tests::of;

/// RM0456 rev 7 table 6.
const RCC: u32 = 0x4602_0C00;
const PWR: u32 = 0x4602_0800;

fn chip() -> Standalone {
    of(Config::new(device()).skip_start_up())
}

/// DS13737 rev 10 table 2: "1 (for STM32U575xG) - 2 (for STM32U575xI)" Mbytes
/// of flash. RM0456 rev 7 section 76.2 has the size in Kbytes in a register.
#[test]
fn the_parts_have_the_flash_of_their_letter() {
    for (name, kbytes) in [("STM32U575ZGTQ", 1024), (PART, 2048)] {
        let part: &'static Description = Box::leak(Box::new(part(name).unwrap()));
        assert_eq!(part.flash, (0x0800_0000, kbytes << 10), "{name}");
        let mut mcu = Standalone::new(Config::new(part)).unwrap();
        assert_eq!(mcu.read(0x0BFA_07A0, Size::Half), Ok(kbytes), "{name}");
    }
}

/// DS13737 rev 10 table 2 has no AES, SAES, PKA or OTFDEC. RM0456 rev 7 table 6
/// has them at these addresses.
#[test]
fn nothing_answers_where_the_u585_has_its_crypto_peripherals() {
    let mut mcu = chip();
    for addr in [0x420C_0000, 0x420C_0C00, 0x420C_2000, 0x420C_5000, 0x420C_5400] {
        let Err(Fault::Component { fault, .. }) = mcu.read(addr, Size::Word) else {
            panic!("{addr:#x} is read")
        };
        assert_eq!(fault, ComponentFault::BadDataAddress { addr });
    }
}

/// RM0456 rev 7 section 11.8.31: AESEN, PKAEN, SAESEN, OTFDEC1EN and OTFDEC2EN
/// are bits 16, 19, 20, 23 and 24 of RCC_AHB2ENR1.
#[test]
fn rcc_has_no_clock_or_reset_of_the_missing_peripherals() {
    let mut mcu = chip();
    for bit in [16, 19, 20, 23, 24] {
        for offset in [0x8C, 0x64] {
            let error = mcu.write(RCC + offset, Size::Word, 0xC000_0000 | 1 << bit).unwrap_err();
            assert!(what(error).contains("reserved bit"), "{offset:#x} {bit}");
        }
    }
}

/// The STM32U585 has the SHSI for its SAES, and the PKA's RAM: RCC_CR's SHSION
/// (RM0456 rev 7 section 11.8.1), RCC_CCIPR2's SAESSEL (section 11.8.47) and
/// PWR_CR2's PKARAMPDS (section 10.10.2).
#[test]
fn the_controls_of_what_the_chip_lacks_are_refused() {
    let mut mcu = chip();
    let enabled = mcu.read(RCC + 0x94, Size::Word).unwrap();
    mcu.write(RCC + 0x94, Size::Word, enabled | 1 << 2).unwrap();
    for (address, value, name) in [
        (RCC, 0x35 | 1 << 14, "SHSION"),
        (RCC + 0xE4, 1 << 11, "SAESSEL"),
        (PWR + 4, 1 << 12, "PKARAMPDS"),
    ] {
        let text = what(mcu.write(address, Size::Word, value).unwrap_err());
        assert!(text.contains(name), "{text}");
    }
}
