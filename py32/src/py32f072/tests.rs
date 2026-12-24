use microsim_core::peripheral::Size;
use microsim_desc::Thresholds;

use super::*;

/// Every part in the description builds into a chip.
#[test]
fn every_part_can_be_built() {
    for listed in f0::py32f072().unwrap().parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}", listed.name);
    }
}

/// Datasheet V1.3 figures 3-1 to 3-4: the LQFP64 has every pad, and the QFN32
/// of either size PC14 and no PF0.
#[test]
fn a_part_has_only_the_pins_of_its_pinout() {
    let has = |name: &str, pad: &str| part(name).unwrap().pins.iter().any(|pin| pin == pad);
    assert!(has(PART, "PC14") && has(PART, "PF0") && has(PART, "PF9"));
    for name in ["PY32F072K1BU6", "PY32F072K3BU7"] {
        assert!(has(name, "PC14") && !has(name, "PF0"), "{name}");
    }
}

/// Reference manual V0.2 section 3.2 has the addresses of COMP3, the DAC, the
/// CTC, CAN and the USB device. They have no model.
#[test]
fn a_peripheral_without_a_model_faults() {
    for (name, address) in [
        ("COMP3", 0x4001_0220),
        ("DAC", 0x4000_7400),
        ("CTC", 0x4000_6C00),
        ("CAN", 0x4000_6400),
        ("USB", 0x4000_5C00),
    ] {
        let mut mcu = Standalone::new(device()).unwrap();
        let fault = mcu.read(address, Size::Word).unwrap_err();
        assert!(fault.to_string().contains(name), "{fault}");
    }
}

/// Reference manual V0.2 sections 8.5.14 to 8.5.16: USBEN, CANEN and DACEN are
/// bits 23, 25 and 29 of RCC_APBENR1, and COMP3EN bit 22 of RCC_APBENR2.
#[test]
fn the_clocks_of_the_added_peripherals_can_be_enabled() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    for (address, bits) in [(0x4002_103C, 1 << 23 | 1 << 25 | 1 << 29), (0x4002_1040, 1 << 22)] {
        let before = mcu.read(address, Size::Word).unwrap();
        mcu.write(address, Size::Word, before | bits).unwrap();
        assert_eq!(mcu.read(address, Size::Word), Ok(before | bits), "{address:#X}");
    }
}

/// Datasheet V1.3 table 5-24: NRST reads low up to 0.2 VCC, and high from
/// 0.7 VCC. Table 5-22: an I/O reads low up to 0.3 VCC.
#[test]
fn nrst_has_a_lower_threshold_than_the_other_pads() {
    let chip = f0::py32f072().unwrap();
    let factors = |levels: &[Thresholds]| (levels[0].low.of_vcc, levels[0].high.of_vcc);
    assert_eq!(factors(&chip.signal_thresholds["NRST"]), (0.2, 0.7));
    assert_eq!(factors(&chip.thresholds), (0.3, 0.7));
}

/// AN1033E V1.7 names version C, which fixes errata of those before it.
#[test]
fn the_chip_is_older_than_version_c_unless_a_test_chooses_it() {
    assert_eq!(device().revision.as_ref().unwrap().name, "pre-C");
    assert!(Config::new(device()).revision("C").is_ok());
}
