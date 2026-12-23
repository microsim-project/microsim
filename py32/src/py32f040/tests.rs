use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::units::Frequency;
use microsim_desc::Limits;

use super::*;

/// Every part in the description builds into a chip.
#[test]
fn every_part_can_be_built() {
    for listed in f0::py32f040().unwrap().parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}", listed.name);
    }
}

/// Datasheet V1.1 tables 1-1 and 1-2: 128, 64 and 32 Kbytes of flash with 16, 8
/// and 4 Kbytes of SRAM. Reference manual V0.2 section 3.2: flash is at
/// 0x0800_0000 and SRAM at 0x2000_0000.
#[test]
fn a_part_has_the_flash_and_the_sram_of_its_size() {
    for (name, flash, ram) in
        [("PY32F040C1BT6", 128, 16), ("PY32F040C18T6", 64, 8), ("PY32F040C16T6", 32, 4)]
    {
        let part = part(name).unwrap();
        let expected = ((0x0800_0000, flash << 10), (0x2000_0000, ram << 10));
        assert_eq!((part.flash, part.ram), expected, "{name}");
    }
}

/// Datasheet V1.1 figures 3-5 and 3-6: the QFN32 with pinout 1 has PC14 and no
/// PF0, and that with pinout 2 PF0 and no PC14.
#[test]
fn a_part_has_only_the_pins_of_its_pinout() {
    let (first, second) = (part("PY32F040K1BU6").unwrap(), part("PY32F040K2BU6").unwrap());
    let has = |part: &Description, pad: &str| part.pins.iter().any(|pin| pin == pad);
    assert!(has(&first, "PC14") && !has(&first, "PF0"));
    assert!(!has(&second, "PC14") && has(&second, "PF0"));
}

/// Datasheet V1.1 table 3-2: pin PF2-NRST. Reference manual V0.2 section 4.3.1:
/// the production value of the user options is 0x2755_D8AA, whose lower half
/// has NRST_MODE, bit 13, at 0, and IWDG_SW, bit 11, at 1. Section 4.3.2:
/// 0xFFE0_001F for the SDK area and the brown-out reset, with BOR_EN, bit 5, at
/// 0.
#[test]
fn pf2_is_the_reset_pin_and_the_brown_out_reset_is_off_as_shipped() {
    assert_eq!(device().nrst.as_deref(), Some("PF2"));
    let config = Config::new(device());
    assert_eq!(config.option_value("NRST_MODE"), 0);
    assert_eq!(config.option_value("IWDG_SW"), 1);
    assert_eq!(config.option_value("RDP"), 0xAA);
    assert_eq!(config.option_value("BOR_EN"), 0);
}

/// Datasheet V1.1 table 3-2: OSC_IN and OSC_OUT are on PF0 and PF1, OSC32_IN
/// and OSC32_OUT on PC14 and PC15.
#[test]
fn the_crystals_are_on_their_pins() {
    let pads = |pads: &Option<[String; 2]>| pads.clone().unwrap();
    assert_eq!(pads(&device().hse_pins), ["PF0", "PF1"]);
    assert_eq!(pads(&device().lse_pins), ["PC14", "PC15"]);
}

/// Datasheet V1.1 table 5-6: the reset time tRSTTEMPO is 4.0 ms typical and
/// 7.5 ms at most.
#[test]
fn the_reset_time_is_4_ms_typical_and_7_5_ms_at_most() {
    let (typical, maximum) = (Some(Time::from_us(4000)), Some(Time::from_us(7500)));
    let expected = Limits { minimum: None, typical, maximum };
    assert_eq!(device().temporization, expected);
}

/// Datasheet V1.1 table 5-17: fLSI is within 3% of 32.768 kHz at 25 °C, and
/// drifts by up to 20% over temperature. tStab(LSI) is 150 µs typical.
#[test]
fn the_lsi_is_as_table_5_17_has_it() {
    let hz = |hz| Some(Frequency::from_hz(hz));
    let expected = Limits { minimum: hz(25_428), typical: hz(32_768), maximum: hz(40_501) };
    assert_eq!(device().lsi_frequency, expected);
    let typical = Some(Time::from_us(150));
    assert_eq!(device().lsi_start_up, Limits { minimum: None, typical, maximum: None });
}

/// A peripheral without a model faults, by its name and its register's.
#[test]
fn a_peripheral_without_a_model_faults() {
    let mut mcu = Standalone::new(device()).unwrap();
    // Reference manual V0.2 section 18.4.1: DIV_DEND.
    let fault = mcu.read(0x4002_3800, Size::Word).unwrap_err();
    assert!(fault.to_string().contains("DIV"), "{fault}");
}
