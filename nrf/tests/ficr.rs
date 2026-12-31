//! FICR. 4413_417 v1.11 section 4.4.

use microsim_core::peripheral::Size;
use microsim_nrf::nrf52840::{Config, Standalone, device};

use crate::chip::{Bus, idle};

const FICR: u32 = 0x1000_0000;

fn part(name: &str) -> Standalone {
    Standalone::new(Config::new(device()).part(name)).unwrap()
}

/// Section 4.2: the flash has 256 pages of 4 kB.
#[test]
fn the_ficr_tells_the_flash() {
    let mut mcu = idle();
    assert_eq!([mcu.get(FICR + 0x010), mcu.get(FICR + 0x014)], [4096, 256]);
}

/// Section 4.4.1.16. The variant is "last two letters of Package Variant and
/// first two characters of Build Code, encoded in ASCII".
#[test]
fn the_ficr_tells_the_part() {
    for (name, package) in
        [("nRF52840-QIAA-F", 0x2004), ("nRF52840-QFAA-F", 0x2000), ("nRF52840-CKAA-F", 0x2005)]
    {
        let mut mcu = part(name);
        let info = [0x100, 0x104, 0x108, 0x10C, 0x110].map(|offset| mcu.get(FICR + offset));
        let variant = u32::from_be_bytes(*b"AAF0");
        assert_eq!(info, [0x5_2840, variant, package, 0x100, 0x400], "{name}");
    }
}

/// Section 4.4.1.20, and the reset values of the TEMP's registers, sections
/// 6.28.1.7, 6.28.1.13 and 6.28.1.23.
#[test]
fn the_ficr_has_the_coefficients_of_the_temperature_sensor() {
    let mut mcu = idle();
    let coefficients = [0x404, 0x41C, 0x444].map(|offset| mcu.get(FICR + offset));
    assert_eq!(coefficients, [0x326, 0x3FEF, 0x50]);
}

/// Sections 4.4.1.3 and 4.4.1.13 to 4.4.1.15.
#[test]
fn a_test_chooses_what_differs_from_chip_to_chip() {
    let config = Config::new(device()).part("nRF52840-QIAA-F");
    let config = config.ficr("DEVICEID0", 0x1234_5678).ficr("DEVICEADDR1", 0xC0DE);
    let mut mcu = Standalone::new(config).unwrap();
    assert_eq!([mcu.get(FICR + 0x060), mcu.get(FICR + 0x0A8)], [0x1234_5678, 0xC0DE]);
    assert_eq!(mcu.read(FICR + 0x061, Size::Byte).unwrap(), 0x56);
    assert_eq!(mcu.get(FICR + 0x0A0), 1);

    let config = Config::new(device()).part("nRF52840-QIAA-F").ficr("SERIAL", 1);
    let Err(error) = Standalone::new(config) else { panic!("built") };
    assert!(error.to_string().contains("its FICR has no register SERIAL"), "{error}");
}

#[test]
fn a_word_of_the_ficr_without_contents_is_a_fault() {
    let text = idle().try_get(FICR + 0xC00).unwrap_err().to_string();
    assert!(text.contains("FICR: TRNG90B_BYTES is not modelled yet"), "{text}");
    let text = idle().try_set(FICR + 0x060, 0).unwrap_err().to_string();
    assert!(text.contains("a write to the FICR"), "{text}");
}

/// Nordic's code tells the chip and its revision from the words at 0x130 and
/// 0x134, which neither 4413_417 nor 4413_679 has. `nrf52_erratas.h` of nrfx
/// v4.7.1 has 8 for the nRF52840 and 3 for its revision 3.
#[test]
fn the_ficr_tells_nordics_code_the_revision() {
    let mut mcu = idle();
    assert_eq!([mcu.get(FICR + 0x130), mcu.get(FICR + 0x134)], [8, 3]);
    let config = Config::new(device()).part("nRF52840-QIAA-F").ficr_word(0x134, 2);
    let mut mcu = Standalone::new(config).unwrap();
    assert_eq!([mcu.get(FICR + 0x130), mcu.get(FICR + 0x134)], [8, 2]);
}

#[test]
fn any_other_word_that_no_document_has_is_a_fault_until_a_test_gives_it() {
    assert!(idle().try_get(FICR + 0x138).is_err());
    let config = || Config::new(device()).part("nRF52840-QIAA-F");
    let mut mcu = Standalone::new(config().ficr_word(0x138, 5)).unwrap();
    assert_eq!(mcu.get(FICR + 0x138), 5);
    assert!(mcu.try_get(FICR + 0x13C).is_err());

    for (offset, why) in [
        (0x100, "its FICR has INFO_PART at 0x100"),
        (0x131, "its FICR has no word at 0x131"),
        (0x1000, "its FICR has no word at 0x1000"),
    ] {
        let Err(error) = Standalone::new(config().ficr_word(offset, 0)) else { panic!("built") };
        assert!(error.to_string().contains(why), "{error}");
    }
}
