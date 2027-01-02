//! The device electronic signature: the unique ID, the size of the flash and
//! the package, which production programs into the information memory.
//!
//! RM0490 rev 6 chapter 31 has the STM32C0's, RM0444 rev 6 chapter 41 the
//! STM32G0's, RM0316 rev 10 chapter 34 the STM32F3's and RM0383 rev 4 chapter
//! 24 the STM32F4's. These two have no code of the package. RM0456 rev 7
//! chapter 76 has the STM32U5's.
//!
//! The size and the package are those of the part. The unique ID differs from
//! chip to chip. A test chooses it with
//! [`Config::unique_id`](crate::Config::unique_id), and without that every chip
//! of a family has the family's ([`Family::unique_id`](crate::Family::unique_id)).
//! See `crate::factory` for how firmware reads them.

#[cfg(any(feature = "stm32f4", feature = "stm32u5"))]
use crate::adc;
use crate::{Description, Voltages};

/// The place of a family's unique ID, and that of a chip whose test chooses
/// none.
#[derive(Clone, Copy, Debug)]
pub struct UniqueId {
    /// The address of its first byte.
    pub address: u32,
    /// Its bytes in the order of their addresses, whole words.
    pub default: &'static [u8],
}

impl UniqueId {
    /// The words of the unique ID `id`, by address.
    pub(crate) fn words(self, id: &[u8]) -> Vec<(u32, u32)> {
        let words = id.as_chunks().0.iter().copied().map(u32::from_le_bytes);
        (self.address..).step_by(4).zip(words).collect()
    }
}

/// X and Y on the wafer, the wafer's number and the lot's in ASCII, as RM0490
/// rev 6 section 31.1 has them. The lot is made up.
const DEFAULT: &[u8] = b"\x01\x00\x01\x00\x01SIM0000";

/// RM0490 rev 6 section 31.1.
pub(crate) const C0: UniqueId = UniqueId { address: 0x1FFF_7550, default: DEFAULT };
/// RM0444 rev 6 section 41.1.
pub(crate) const G0: UniqueId = UniqueId { address: 0x1FFF_7590, default: DEFAULT };
/// RM0316 rev 10 section 34.1, which prints the address as "0x1FFF F7AC7590",
/// with a leftover behind it.
pub(crate) const F3: UniqueId = UniqueId { address: 0x1FFF_F7AC, default: DEFAULT };
/// RM0383 rev 4 section 24.1.
pub(crate) const F4: UniqueId = UniqueId { address: 0x1FFF_7A10, default: DEFAULT };

/// RM0456 rev 7 section 76.1.
pub(crate) const U5: UniqueId = UniqueId { address: 0x0BFA_0700, default: DEFAULT };

/// The registers of the size and the package, which have 16 bits, are read as
/// words by ST's drivers.
// TODO: check on hardware what the upper half of each reads, as for the G0. No
// document says. It is 0 here.
pub(crate) fn c0(device: &Description, _: &Voltages) -> Vec<(u32, u32)> {
    // RM0490 rev 6 section 31.3, for the STM32C031xx.
    let package = match device.package.as_str() {
        "TSSOP20" => Some(0b0010),
        "UFQFPN28" => Some(0b0011),
        "UFQFPN32" | "LQFP32" => Some(0b0100),
        "UFQFPN48" | "LQFP48" => Some(0b0101),
        _ => None,
    };
    let package = package.filter(|_| device.chip == "STM32C031");
    size_and_package(device, 0x1FFF_75A0, package)
}

/// As [`c0`], from RM0444 rev 6 sections 41.2 and 41.3.
///
/// Section 41.3 has no code for the STM32G071's WLCSP25, so there the package
/// is not modelled.
///
/// No document says what the rest of the two words holds. Those of a
/// revision B STM32G071RBT6 on a NUCLEO-G071RB read 0xFF01_FF0C and
/// 0xFFFF_0080 (ENG-1147, 2026-12-22), so the words have those bits here.
pub(crate) fn g0(device: &Description, _: &Voltages) -> Vec<(u32, u32)> {
    let package = match device.package.as_str() {
        "UFQFPN28" => Some(0b0000),
        "UFQFPN28N" => Some(0b0001),
        "UFQFPN32" | "LQFP32" => Some(0b0100),
        "UFQFPN32N" | "LQFP32N" => Some(0b0101),
        "UFQFPN48" | "LQFP48" => Some(0b1000),
        "LQFP64" => Some(0b1100),
        _ => None,
    };
    let package = package.filter(|_| device.chip == "STM32G071");
    let words = size_and_package(device, 0x1FFF_75E0, package);
    let rest = |address| if address == 0x1FFF_7500 { 0xFF01_FF00 } else { 0xFFFF_0000 };
    words.into_iter().map(|(address, word)| (address, rest(address) | word)).collect()
}

/// The size of the flash, from RM0316 rev 10 section 34.2.
pub(crate) fn f3(device: &Description, _: &Voltages) -> Vec<(u32, u32)> {
    size_and_package(device, 0x1FFF_F7CC, None)
}

/// The size of the flash, from RM0383 rev 4 section 24.2: the half-word at
/// 0x1FFF_7A22. The ADC's calibration follows it.
// TODO: check on hardware what the half-word before it reads. No document says.
// It is 0 here.
#[cfg(feature = "stm32f4")]
pub(crate) fn f4(device: &Description, voltages: &Voltages) -> Vec<(u32, u32)> {
    let size = (0x1FFF_7A20, (device.flash.1 / 1024) << 16);
    [size].into_iter().chain(adc::f4::calibration(voltages)).collect()
}

/// The size of the flash and the package, from RM0456 rev 7 sections 76.2 and
/// 76.3, which has no code for the UFQFPN48 and the UFBGA64 with the SMPS, and
/// the calibration of the temperature sensor and VREFINT. All have 16
/// bits.
// TODO: check on hardware what the rest of each word reads. No document says.
// It is 0 here.
#[cfg(feature = "stm32u5")]
pub(crate) fn u5(device: &Description, voltages: &Voltages) -> Vec<(u32, u32)> {
    let package = match device.package.as_str() {
        "LQFP64" => Some(0b00000),
        "WLCSP72_SMPS" => Some(0b00001),
        "LQFP100" => Some(0b00010),
        "LQFP48" => Some(0b00101),
        "LQFP64_SMPS" => Some(0b01000),
        "LQFP100_SMPS" => Some(0b01010),
        "LQFP48_SMPS" => Some(0b01101),
        "UFBGA64" => Some(0b10010),
        "UFBGA100" => Some(0b10011),
        "UFBGA100_SMPS" => Some(0b11101),
        "WLCSP56_SMPS" => Some(0b11110),
        "UFBGA132" => Some(0b00011),
        "LQFP144" => Some(0b00100),
        "UFBGA169" | "TFBGA169" => Some(0b00111),
        "WLCSP90_SMPS" => Some(0b01001),
        "UFBGA132_SMPS" => Some(0b01011),
        "LQFP144_SMPS" => Some(0b01100),
        "UFBGA169_SMPS" | "TFBGA169_SMPS" => Some(0b01111),
        "WLCSP208_DSI_SMPS" => Some(0b11011),
        "TFBGA216_DSI_SMPS" => Some(0b11100),
        "WLCSP150_SMPS" | "WLCSP150_DSI_SMPS" => Some(0b11111),
        _ => None,
    };
    let package = package.map(|code| (0x0BFA_0500, code));
    let size = (0x0BFA_07A0, device.flash.1 / 1024);
    package.into_iter().chain([size]).chain(adc::adc4::calibration(voltages)).collect()
}

/// The size of the flash in Kbytes at `size`, and the code of the package if
/// there is one.
fn size_and_package(device: &Description, size: u32, package: Option<u32>) -> Vec<(u32, u32)> {
    let package = package.map(|code| (0x1FFF_7500, code));
    package.into_iter().chain([(size, device.flash.1 / 1024)]).collect()
}

#[cfg(all(
    test,
    feature = "stm32c0",
    feature = "stm32f3",
    feature = "stm32g0",
    feature = "stm32u5"
))]
mod tests {
    use microsim_core::peripheral::Size;

    use crate::{
        Config, Description, Standalone, stm32c031, stm32f303, stm32g071, stm32u5a5, stm32u5a9,
        stm32u545, stm32u585,
    };

    /// A chip of the part `part`.
    fn chip(part: Description) -> Standalone {
        Standalone::new(Config::new(Box::leak(Box::new(part)))).unwrap()
    }

    /// RM0490 rev 6 section 31.2: "0x040 corresponds to 64 Kbytes". Section
    /// 31.3 has the codes of the packages.
    #[test]
    fn an_stm32c031_has_the_size_of_its_flash_and_the_code_of_its_package() {
        for (part, size, package) in [
            ("STM32C031F4P", 16, 0b0010),
            ("STM32C031G6U", 32, 0b0011),
            ("STM32C031K4T", 16, 0b0100),
            ("STM32C031K6U", 32, 0b0100),
            ("STM32C031C4T", 16, 0b0101),
            ("STM32C031C6U", 32, 0b0101),
        ] {
            let mut mcu = chip(stm32c031::part(part).unwrap());
            assert_eq!(mcu.read(0x1FFF_75A0, Size::Half), Ok(size), "{part}");
            assert_eq!(mcu.read(0x1FFF_7500, Size::Half), Ok(package), "{part}");
        }
    }

    /// RM0444 rev 6 sections 41.2 and 41.3, whose codes tell the GP and the N
    /// versions apart. PKG\[3:0\] is bits 3:0, and bits 15:4 are reserved.
    #[test]
    fn an_stm32g071_has_the_size_of_its_flash_and_the_code_of_its_package() {
        for (part, size, package) in [
            ("STM32G071G8U", 64, 0b0000),
            ("STM32G071GBUN", 128, 0b0001),
            ("STM32G071K8T", 64, 0b0100),
            ("STM32G071KBU", 128, 0b0100),
            ("STM32G071K8TN", 64, 0b0101),
            ("STM32G071KBUN", 128, 0b0101),
            ("STM32G071C8T", 64, 0b1000),
            ("STM32G071CBU", 128, 0b1000),
            ("STM32G071RBT", 128, 0b1100),
        ] {
            let mut mcu = chip(stm32g071::part(part).unwrap());
            assert_eq!(mcu.read(0x1FFF_75E0, Size::Half), Ok(size), "{part}");
            assert_eq!(
                mcu.read(0x1FFF_7500, Size::Half).map(|word| word & 0xF),
                Ok(package),
                "{part}"
            );
        }
    }

    /// RM0444 rev 6 sections 41.2 and 41.3 give the low halves of the words. A
    /// revision B STM32G071RBT6 on a NUCLEO-G071RB reads 0xFF01_FF0C and
    /// 0xFFFF_0080 in all (ENG-1147, 2026-12-22).
    #[test]
    fn an_stm32g071_has_the_rest_of_the_words_as_the_chip_reads() {
        let mut mcu = chip(stm32g071::part("STM32G071RBT").unwrap());
        assert_eq!(mcu.read(0x1FFF_7500, Size::Word), Ok(0xFF01_FF0C));
        assert_eq!(mcu.read(0x1FFF_75E0, Size::Word), Ok(0xFFFF_0080));
    }

    /// RM0444 rev 6 section 41.3 has no code for the WLCSP25, and one for an
    /// LQFP64 but none for a UFBGA64.
    #[test]
    fn a_package_without_a_code_is_a_fault() {
        for part in ["STM32G071EBY", "STM32G071RBI"] {
            let mut mcu = chip(stm32g071::part(part).unwrap());
            assert_eq!(mcu.read(0x1FFF_75E0, Size::Half), Ok(128), "{part}");
            assert!(mcu.read(0x1FFF_7500, Size::Half).is_err(), "{part}");
        }
    }

    /// RM0490 rev 6 section 31.1 and RM0444 rev 6 section 41.1: 96 bits, of
    /// which UID\[31:0\] is at offset 0.
    #[test]
    fn the_unique_id_is_as_the_test_chose_it() {
        let id: Vec<u8> = (1..=12).collect();
        for (device, base) in
            [(stm32c031::device(), 0x1FFF_7550), (stm32g071::device(), 0x1FFF_7590)]
        {
            let mut mcu = Standalone::new(Config::new(device).unique_id(&id).unwrap()).unwrap();
            let words = [0, 4, 8].map(|offset| mcu.read(base + offset, Size::Word).unwrap());
            assert_eq!(words, [0x0403_0201, 0x0807_0605, 0x0C0B_0A09]);
            assert_eq!(mcu.read(base + 5, Size::Byte), Ok(6));
            assert!(mcu.read(base + 12, Size::Word).is_err());
        }
    }

    /// RM0490 rev 6 section 31.1: the coordinates on the wafer, the wafer's
    /// number in bits 39 to 32, and the lot's in ASCII from bit 40 on.
    #[test]
    fn without_a_choice_the_unique_id_is_the_same_in_every_run() {
        let mut mcu = Standalone::new(stm32c031::device()).unwrap();
        let id: Vec<u8> = (0..12)
            .map(|offset| mcu.read(0x1FFF_7550 + offset, Size::Byte).unwrap() as u8)
            .collect();
        assert_eq!(id[..5], [1, 0, 1, 0, 1]);
        assert_eq!(&id[5..], b"SIM0000");
    }

    #[test]
    fn a_unique_id_of_another_length_is_refused() {
        let why = Config::new(stm32c031::device()).unique_id(&[0; 16]).unwrap_err();
        assert_eq!(why.to_string(), "the unique ID of the STM32C031C6T has 12 bytes, not 16");
    }

    /// RM0316 rev 10 sections 34.1 and 34.2.
    #[test]
    fn the_stm32f303_has_a_unique_id_and_the_size_of_its_flash() {
        let config = Config::new(stm32f303::device()).unique_id(&[7; 12]).unwrap();
        let mut mcu = crate::testing::boot0_low(config).unwrap();
        for offset in [0, 4, 8] {
            assert_eq!(mcu.read(0x1FFF_F7AC + offset, Size::Word), Ok(0x0707_0707));
        }
        assert_eq!(mcu.read(0x1FFF_F7CC, Size::Half), Ok(512));
    }

    /// RM0456 rev 7 sections 76.1 to 76.3: the unique ID, the size of the flash
    /// in Kbytes and the package's code, "01000: LQFP64 SMPS".
    #[test]
    fn the_stm32u545_has_a_unique_id_its_flash_size_and_its_package() {
        let id: Vec<u8> = (1..=12).collect();
        let config = Config::new(stm32u545::device()).unique_id(&id).unwrap();
        let mut mcu = stm32u545::Standalone::new(config).unwrap();
        let words = [0, 4, 8].map(|offset| mcu.read(0x0BFA_0700 + offset, Size::Word).unwrap());
        assert_eq!(words, [0x0403_0201, 0x0807_0605, 0x0C0B_0A09]);
        assert_eq!(mcu.read(0x0BFA_07A0, Size::Half), Ok(512));
        assert_eq!(mcu.read(0x0BFA_0500, Size::Half), Ok(0b01000));
    }

    /// RM0456 rev 7 section 76.3, which has no code for the UFQFPN48, with and
    /// without the SMPS, and for the UFBGA64 with it.
    #[test]
    fn an_stm32u5_has_the_code_of_its_package() {
        for (part, code) in [
            ("STM32U545RET", Some(0b00000)),
            ("STM32U545JEYQ", Some(0b00001)),
            ("STM32U545VET", Some(0b00010)),
            ("STM32U545CET", Some(0b00101)),
            ("STM32U545RETQ", Some(0b01000)),
            ("STM32U545VETQ", Some(0b01010)),
            ("STM32U545CETQ", Some(0b01101)),
            ("STM32U545REI", Some(0b10010)),
            ("STM32U545VEI", Some(0b10011)),
            ("STM32U545VEIQ", Some(0b11101)),
            ("STM32U545NEYQ", Some(0b11110)),
            ("STM32U545CEU", None),
            ("STM32U545CEUQ", None),
            ("STM32U545REIQ", None),
            ("STM32U585QII", Some(0b00011)),
            ("STM32U585ZIT", Some(0b00100)),
            ("STM32U585AII", Some(0b00111)),
            ("STM32U585RITQ", Some(0b01000)),
            ("STM32U585OIYQ", Some(0b01001)),
            ("STM32U585QIIQ", Some(0b01011)),
            ("STM32U585ZITQ", Some(0b01100)),
            ("STM32U585AIIQ", Some(0b01111)),
            ("STM32U585CIU", None),
            ("STM32U5A5QJI", Some(0b00011)),
            ("STM32U5A5ZJT", Some(0b00100)),
            ("STM32U5A5AJH", Some(0b00111)),
            ("STM32U5A5QIIQ", Some(0b01011)),
            ("STM32U5A5ZJTQ", Some(0b01100)),
            ("STM32U5A5AJHQ", Some(0b01111)),
            ("STM32U5A5ZJYQ", Some(0b11111)),
            ("STM32U5A9ZJYQ", Some(0b11111)),
            ("STM32U5A9BJYQ", Some(0b11011)),
            ("STM32U5A9NJHQ", Some(0b11100)),
        ] {
            let part_name = part;
            let part = match &part[..9] {
                "STM32U545" => stm32u545::part(part),
                "STM32U585" => stm32u585::part(part),
                "STM32U5A9" => stm32u5a9::part(part),
                _ => stm32u5a5::part(part),
            };
            let part = Box::leak(Box::new(part.unwrap()));
            let mut mcu = stm32u545::Standalone::new(Config::new(part)).unwrap();
            assert_eq!(mcu.read(0x0BFA_0500, Size::Half).ok(), code, "{part_name}");
        }
    }

    /// DS14216 rev 5 tables 16, 17, 37 and 111: results of 14 bits at 3.0 V, of
    /// 752 mV at 30 °C, 2.5 mV more for each degree up to 130 °C, and 1.215 V.
    #[test]
    fn the_stm32u545_has_its_calibration_words() {
        let config = Config::new(stm32u545::device()).params(crate::Param::Typical);
        let mut mcu = stm32u545::Standalone::new(config).unwrap();
        for (address, volts) in [(0x0BFA_0710, 0.752), (0x0BFA_0742, 1.002)] {
            let expected = (volts / 3.0 * 16384.0_f64).round() as u32;
            assert_eq!(mcu.read(address, Size::Half), Ok(expected));
        }
        // VREFINT_CAL is at an odd address.
        let bytes = [0x0BFA_07A5, 0x0BFA_07A6].map(|at| mcu.read(at, Size::Byte).unwrap());
        assert_eq!(bytes[0] | bytes[1] << 8, (1.215 / 3.0 * 16384.0_f64).round() as u32);
    }
}
