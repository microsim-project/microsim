use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::units::Frequency;
use microsim_desc::Limits;

use super::*;

/// Every part in the description builds into a chip.
#[test]
fn every_part_can_be_built() {
    for listed in f0::py32f071_e().unwrap().parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}", listed.name);
    }
}

/// Datasheet V1.4 table 1-1: the flash memory and the SRAM of each part.
#[test]
fn a_part_has_the_flash_and_the_sram_of_its_size() {
    for (name, flash, ram) in
        [("PY32F071R1BU7-E", 128, 16), ("PY32F071C18T7-E", 64, 8), ("PY32F071E18U7-E", 64, 8)]
    {
        let part = part(name).unwrap();
        let expected = ((0x0800_0000, flash << 10), (0x2000_0000, ram << 10));
        assert_eq!((part.flash, part.ram), expected, "{name}");
    }
}

/// Datasheet V1.4 figure 3-6: the QFN24 has PC14 on pin 1, PB0 on 12, VCC on 13
/// and PB9 on 24, and VSS on the pad under it.
#[test]
fn the_qfn24_has_the_pads_of_its_figure() {
    let chip = f0::py32f071_e().unwrap();
    let package = chip.packages.iter().find(|listed| listed.name == "QFN24_E1").unwrap();
    let on = |pin: &str| {
        let mut listed = package.pins.iter().chain(&package.supplies);
        listed.find(|(number, _)| number == pin).unwrap().1.clone()
    };
    for (pin, expected) in
        [("1", "PC14"), ("12", "PB0"), ("13", "VCC"), ("24", "PB9"), ("EP", "VSS")]
    {
        assert_eq!(on(pin), [expected], "{pin}");
    }
}

/// Datasheet V1.4 table 1-1 has no CAN. Reference manual V0.2 section 8.5.17:
/// CANSEL is bit 6 of RCC_CCIPR.
#[test]
fn the_chip_has_no_can() {
    assert!(f0::py32f071_e().unwrap().peripherals.iter().all(|listed| listed.name != "CAN"));
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    assert!(mcu.read(0x4000_6400, Size::Word).is_err());
    assert!(mcu.write(0x4002_1054, Size::Word, 1 << 6).is_err());
}

/// Reference manual V0.2 sections 8.5.14 to 8.5.17: USBEN, CTCEN and DACEN
/// are bits 23, 27 and 29 of RCC_APBENR1, TIMDIV_EN bit 10, COMP3EN bit 22 of
/// RCC_APBENR2, and COMP3SEL bit 10 of RCC_CCIPR.
#[test]
fn the_clocks_of_the_added_peripherals_can_be_enabled() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let added = 1 << 10 | 1 << 23 | 1 << 27 | 1 << 29;
    for (address, bits) in [(0x4002_103C, added), (0x4002_1040, 1 << 22), (0x4002_1054, 1 << 10)] {
        let before = mcu.read(address, Size::Word).unwrap();
        mcu.write(address, Size::Word, before | bits).unwrap();
        assert_eq!(mcu.read(address, Size::Word), Ok(before | bits), "{address:#X}");
    }
}

/// Datasheet V1.4 table 3-2: pin PF2-NRST. Reference manual V0.2 section 4.3.1:
/// the production value of the user options is 0x2755_D8AA, whose lower half
/// has NRST_MODE, bit 13, at 0, and IWDG_SW, bit 11, at 1. Section 4.3.2:
/// 0xFFE0_0000 for the brown-out reset, with BOR_EN, bit 5, at 0.
#[test]
fn pf2_is_the_reset_pin_and_the_brown_out_reset_is_off_as_shipped() {
    assert_eq!(device().nrst.as_deref(), Some("PF2"));
    let config = Config::new(device());
    assert_eq!(config.option_value("NRST_MODE"), 0);
    assert_eq!(config.option_value("IWDG_SW"), 1);
    assert_eq!(config.option_value("RDP"), 0xAA);
    assert_eq!(config.option_value("BOR_EN"), 0);
}

/// Datasheet V1.4 table 5-6: the reset time tRSTTEMPO is 4.0 ms typical and
/// 7.5 ms at most.
#[test]
fn the_reset_time_is_4_ms_typical_and_7_5_ms_at_most() {
    let (typical, maximum) = (Some(Time::from_us(4000)), Some(Time::from_us(7500)));
    let expected = Limits { minimum: None, typical, maximum };
    assert_eq!(device().temporization, expected);
}

/// Datasheet V1.4 table 5-17: fLSI is within 3% of 32.768 kHz at 25 °C, and
/// drifts by up to 20% over temperature. tStab(LSI) is 150 µs typical.
#[test]
fn the_lsi_is_as_table_5_17_has_it() {
    let hz = |hz| Some(Frequency::from_hz(hz));
    let expected = Limits { minimum: hz(25_428), typical: hz(32_768), maximum: hz(40_501) };
    assert_eq!(device().lsi_frequency, expected);
    let typical = Some(Time::from_us(150));
    assert_eq!(device().lsi_start_up, Limits { minimum: None, typical, maximum: None });
}

/// No document names a silicon revision of the PY32F071-E.
#[test]
fn the_chip_has_no_revisions() {
    assert!(device().revision.is_none());
}

/// Datasheet V1.4 table 3-3: AF9 of PA12 is SPI1_SCK/I2S1_CK, where the
/// PY32F071 has I2S_CKIN. The same on PC9 in table 3-5.
#[test]
fn the_i2s_clock_is_on_pa12_and_pc9() {
    let chip = f0::py32f071_e().unwrap();
    for name in ["PA12", "PC9"] {
        let pad = chip.pads.iter().find(|pad| pad.name == name).unwrap();
        assert!(format!("{pad:?}").contains("I2S_CK\""), "{pad:?}");
    }
}

/// Reference manual V0.2 section 35.9.1: DBG_IDCODE is 0x0618_8061. Section
/// 8.5.16: DBGEN is bit 10 of RCC_APBENR2.
#[test]
fn dbg_idcode_is_0x0618_8061() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.write(0x4002_1040, Size::Word, 1 << 10).unwrap();
    assert_eq!(mcu.read(0x4001_5800, Size::Word), Ok(0x0618_8061));
}

/// Reference manual V0.2 section 13.1.2: the SysTick calibration value is 9000.
#[test]
fn the_systick_calibration_value_is_9000() {
    let microsim_desc::Core::Arm(core) = f0::py32f071_e().unwrap().core else {
        panic!("the core is not a Cortex-M0+");
    };
    assert_eq!(core.systick.unwrap().calibration, 9000);
}

/// Datasheet V1.4 table 5-19: a page, a sector or the flash is erased in 3.5
/// ms, typical, and 4.5 ms at most.
#[test]
fn an_erasure_takes_3_5_ms_typical() {
    let chip = f0::py32f071_e().unwrap();
    let limits = chip.parameter("tERASE").unwrap().time().unwrap();
    let us = |us| Some(Time::from_us(us));
    assert_eq!((limits.typical, limits.maximum), (us(3500), us(4500)));
}
