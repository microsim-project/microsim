//! What the STM32U5A9 has of its own. The tests of the STM32U599 and STM32U585
//! cover the rest. RM0456 rev 7 and DS13543 rev 3.

use microsim_core::peripheral::Size;

use super::*;
use crate::rcc::u5::tests::of;

/// DS13543 rev 3 table 2: an STM32U5A9 has the AES, the SAES, the PKA and the
/// OTFDECs, which RM0456 rev 7 table 6 has at these addresses, and an STM32U599
/// does not.
#[test]
fn the_chip_has_the_crypto_peripherals() {
    for (device, is_there) in [(device(), true), (crate::stm32u599::device(), false)] {
        let mut mcu = of(Config::new(device).skip_start_up());
        // AESEN, PKAEN, SAESEN, OTFDEC1EN and OTFDEC2EN of RCC_AHB2ENR1.
        let enabled = mcu.write(0x4602_0C8C, Size::Word, 0xC198_0000 | 1 << 16);
        assert_eq!(enabled.is_ok(), is_there);
        for addr in [0x420C_0000, 0x420C_0C00, 0x420C_2000, 0x420C_5000, 0x420C_5400] {
            assert_eq!(mcu.read(addr, Size::Word).is_ok(), is_there, "{addr:#x}");
        }
    }
}
