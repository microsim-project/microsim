//! What the STM32U535 has of its own. The tests of the STM32U545 cover what the
//! two share. RM0456 rev 7 and DS14217 rev 5.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::{ComponentFault, Fault};
use microsim_loader::{EM_ARM, elf_parse};

use super::*;

/// RM0456 rev 7 table 6.
const RCC: u32 = 0x4602_0C00;
const PWR: u32 = 0x4602_0800;

const SPIN: &[u8] = thumb_asm!(".word 0x20001000, main\n .thumb_func\nmain:\n nop\n b main");

/// The chip, spinning.
fn chip() -> Standalone {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(SPIN, EM_ARM).unwrap()).unwrap();
    mcu
}

/// What a write is refused with.
#[track_caller]
fn refusal(mcu: &mut Standalone, address: u32, value: u32) -> String {
    mcu.write(address, Size::Word, value).unwrap_err().to_string()
}

/// DS14217 rev 5 table 2 and section 7: B, C and E are 128, 256 and 512 Kbytes
/// of flash. All have 192 Kbytes of SRAM1 and 64 of SRAM2.
#[test]
fn the_parts_have_the_flash_of_their_letter() {
    for (name, kbytes) in [("STM32U535RBTQ", 128), ("STM32U535RCTQ", 256), (PART, 512)] {
        let part = part(name).unwrap();
        assert_eq!(part.flash, (0x0800_0000, kbytes << 10), "{name}");
        assert_eq!(part.ram, (0x2000_0000, 0x3_0000));
        assert_eq!(part.sram2, Some((0x2003_0000, 0x1_0000)));
    }
    let error = part("STM32U535RETxQ").unwrap_err();
    assert_eq!(error.message, "STM32U535 has no part STM32U535RETxQ");
}

/// RM0456 rev 7 section 76.2: the size of the flash in Kbytes, for each part.
#[test]
fn the_flash_size_register_has_the_size_of_the_part() {
    for (name, kbytes) in [("STM32U535RBTQ", 128), ("STM32U535RCTQ", 256), (PART, 512)] {
        let part: &'static Description = Box::leak(Box::new(part(name).unwrap()));
        let mut mcu = Standalone::new(Config::new(part)).unwrap();
        assert_eq!(mcu.read(0x0BFA_07A0, Size::Half), Ok(kbytes), "{name}");
    }
}

/// RM0456 rev 7 section 75.12.4: DEV_ID is 0x455 for the STM32U535 and
/// STM32U545.
#[test]
fn idcode_is_that_of_the_u545() {
    assert_eq!(chip().read(0xE004_4000, Size::Word), Ok(0x1003_6455));
}

/// DS14217 rev 5 table 2 has no AES, SAES, PKA or OTFDEC1. RM0456 rev 7 table 6
/// has them at these addresses.
#[test]
fn nothing_answers_where_the_u545_has_its_crypto_peripherals() {
    let mut mcu = chip();
    for addr in [0x420C_0000, 0x420C_0C00, 0x420C_2000, 0x420C_5000] {
        let Err(Fault::Component { fault, .. }) = mcu.read(addr, Size::Word) else {
            panic!("{addr:#x} is read")
        };
        assert_eq!(fault, ComponentFault::BadDataAddress { addr });
    }
}

/// RM0456 rev 7 section 11.8.31: AESEN, PKAEN, SAESEN and OTFDEC1EN are bits
/// 16, 19, 20 and 23 of RCC_AHB2ENR1. Section 11.8.24 has the same bits in
/// RCC_AHB2RSTR1.
#[test]
fn rcc_has_no_clock_or_reset_of_the_missing_peripherals() {
    let mut mcu = chip();
    for bit in [16, 19, 20, 23] {
        for offset in [0x8C, 0x64] {
            let text = refusal(&mut mcu, RCC + offset, 0x4000_0000 | 1 << bit);
            assert!(text.contains("reserved bit"), "{offset:#x} {bit}: {text}");
        }
    }
}

/// RM0456 rev 7 has RCC_CR's SHSION (section 11.8.1), RCC_CCIPR2's SAESSEL
/// (section 11.8.47) and PWR_CR2's PKARAMPDS (section 10.10.2) for the whole
/// series, but DS14217 rev 5 has no SHSI, SAES or PKA. The HSI48, next to the
/// SHSI, starts.
#[test]
fn the_controls_of_what_the_chip_lacks_are_refused() {
    let mut mcu = chip();
    for (address, value, what) in [
        (RCC, 0x35 | 1 << 14, "SHSION"),
        (RCC + 0xE4, 1 << 11, "SAESSEL"),
        (PWR + 4, 1 << 12, "PKARAMPDS"),
    ] {
        if address == PWR + 4 {
            // PWREN of RCC_AHB3ENR.
            let enabled = mcu.read(RCC + 0x94, Size::Word).unwrap();
            mcu.write(RCC + 0x94, Size::Word, enabled | 1 << 2).unwrap();
        }
        let text = refusal(&mut mcu, address, value);
        assert!(text.contains(what), "{text}");
    }
    mcu.write(RCC, Size::Word, 0x35 | 1 << 12).unwrap();
    mcu.advance_to(microsim_core::sim::Time::from_us(10)).unwrap();
    assert_eq!(mcu.read(RCC, Size::Word), Ok(0x35 | 0b11 << 12));
}
