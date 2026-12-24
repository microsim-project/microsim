//! Tests of the CRC of the STM32U545, on the whole chip: RM0456 rev 7 chapter
//! 24.

use microsim_core::sim::Time;

use super::*;
use crate::rcc::u5::tests::{chip, pass};
use crate::stm32u545::Standalone;

/// RM0456 rev 7 table 6.
const CRC: u32 = 0x4002_3000;
const RCC_AHB1ENR: u32 = 0x4602_0C88;

/// The chip with the CRC clocked, by CRCEN (section 11.8.29).
fn clocked() -> Standalone {
    let mut mcu = chip();
    let enabled = mcu.read(RCC_AHB1ENR, Size::Word).unwrap();
    mcu.write(RCC_AHB1ENR, Size::Word, enabled | 1 << 12).unwrap();
    mcu
}

/// The CRC of `"123456789"`, as two words and a byte, with CRC_CR at `cr`.
fn check_value(cr: u32) -> u32 {
    let mut mcu = clocked();
    mcu.write(CRC + reg::CR, Size::Word, cr).unwrap();
    for (size, data) in [(Size::Word, 0x3132_3334), (Size::Word, 0x3536_3738), (Size::Byte, 0x39)] {
        mcu.write(CRC + reg::DR, size, data).unwrap();
        pass(&mut mcu, Time::from_us(10));
    }
    mcu.read(CRC + reg::DR, Size::Word).unwrap()
}

/// RM0456 rev 7 section 24.2: "Uses CRC-32 (Ethernet) polynomial: 0x4C11DB7",
/// and section 24.3.3: "a CRC for 5 bytes can be computed with a word write
/// followed by a byte write". The values are the check values of CRC-32/MPEG-2,
/// and of CRC-32, whose last step inverts the result.
#[test]
fn the_u545_has_the_crc_of_the_c031() {
    assert_eq!(check_value(0), 0x0376_E6E7);
    assert_eq!(check_value(0b01 << 5 | REV_OUT), !0xCBF4_3926);
}

/// RM0456 rev 7 section 24.4.2: "General-purpose 32-bit data register bits".
#[test]
fn crc_idr_has_32_bits_on_the_u545() {
    let mut mcu = clocked();
    mcu.write(CRC + reg::IDR, Size::Word, 0xA5A5_5A5A).unwrap();
    mcu.write(CRC + reg::CR, Size::Word, RESET).unwrap();
    assert_eq!(mcu.read(CRC + reg::IDR, Size::Word), Ok(0xA5A5_5A5A));
}
