use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::units::Frequency;
use microsim_desc::Limits;
use microsim_loader::Segment;

use super::*;

/// Every part in the description builds into a chip.
#[test]
fn every_part_can_be_built() {
    for listed in f0::py32f040_e().unwrap().parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}", listed.name);
    }
}

/// Datasheet V1.2 table 1-1: 128, 64 and 32 Kbytes of flash with 16, 8
/// and 4 Kbytes of SRAM. Reference manual V0.2 section 3.2: flash is at
/// 0x0800_0000 and SRAM at 0x2000_0000.
#[test]
fn a_part_has_the_flash_and_the_sram_of_its_size() {
    for (name, flash, ram) in
        [("PY32F040C1BT7-E", 128, 16), ("PY32F040C18T7-E", 64, 8), ("PY32F040C16T7-E", 32, 4)]
    {
        let part = part(name).unwrap();
        let expected = ((0x0800_0000, flash << 10), (0x2000_0000, ram << 10));
        assert_eq!((part.flash, part.ram), expected, "{name}");
    }
}

/// Datasheet V1.2 figures 3-4 and 3-5: the QFN32 with pinout 3 has PC14 and no
/// PF0, and that with pinout 2 PF0 and no PC14.
#[test]
fn a_part_has_only_the_pins_of_its_pinout() {
    let (third, second) = (part("PY32F040K3BU7-E").unwrap(), part("PY32F040K2BU7-E").unwrap());
    let has = |part: &Description, pad: &str| part.pins.iter().any(|pin| pin == pad);
    assert!(has(&third, "PC14") && !has(&third, "PF0"));
    assert!(!has(&second, "PC14") && has(&second, "PF0"));
}

/// Datasheet V1.2 table 3-2: pin PF2-NRST. Reference manual V0.2 section 4.3.1:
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

/// Datasheet V1.2 table 3-2: OSC_IN and OSC_OUT are on PF0 and PF1, OSC32_IN
/// and OSC32_OUT on PC14 and PC15.
#[test]
fn the_crystals_are_on_their_pins() {
    let pads = |pads: &Option<[String; 2]>| pads.clone().unwrap();
    assert_eq!(pads(&device().hse_pins), ["PF0", "PF1"]);
    assert_eq!(pads(&device().lse_pins), ["PC14", "PC15"]);
}

/// Datasheet V1.2 table 5-6: the reset time tRSTTEMPO is 4.0 ms typical and
/// 7.5 ms at most.
#[test]
fn the_reset_time_is_4_ms_typical_and_7_5_ms_at_most() {
    let (typical, maximum) = (Some(Time::from_us(4000)), Some(Time::from_us(7500)));
    let expected = Limits { minimum: None, typical, maximum };
    assert_eq!(device().temporization, expected);
}

/// Datasheet V1.2 table 5-17: fLSI is within 3% of 32.768 kHz at 25 °C, and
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
    // Reference manual V0.2 section 19.4.1: DIV_DEND.
    let fault = mcu.read(0x4002_3800, Size::Word).unwrap_err();
    assert!(fault.to_string().contains("DIV"), "{fault}");
}

/// Reference manual V0.2 section 14.2: CRC-32 of the polynomial 0x04C1_1DB7,
/// from 0xFFFF_FFFF. Section 8.5.13: CRCEN is bit 12 of RCC_AHBENR.
#[test]
fn the_crc_is_of_the_ethernet_polynomial() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let clocked = mcu.read(0x4002_1038, Size::Word).unwrap();
    mcu.write(0x4002_1038, Size::Word, clocked | 1 << 12).unwrap();
    mcu.write(0x4002_3000, Size::Word, 0).unwrap();
    mcu.load(&[Segment { addr: 0x0800_0000, data: SPIN.to_vec() }]).unwrap();
    mcu.advance_to(Time::from_us(10)).unwrap();
    // The CRC of four bytes of 0 in the manner of the unit, most significant
    // bit first and without a final inversion.
    assert_eq!(mcu.read(0x4002_3000, Size::Word), Ok(0xC704_DD7B));
}

/// Reference manual V0.2 section 27.3.5: tWWDG = tPCLK × 4096 × 2^WDGTB ×
/// (T[5:0] + 1). PCLK is 8 MHz, so T at 0x42 gives 1.536 ms. Section 8.5.19:
/// WWDGRSTF is bit 30 of RCC_CSR.
#[test]
fn the_window_watchdog_resets_the_chip() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&[Segment { addr: 0x0800_0000, data: SPIN.to_vec() }]).unwrap();
    mcu.write(0x4002_103C, Size::Word, 1 << 11).unwrap();
    mcu.write(0x4000_2C00, Size::Word, 1 << 7 | 0x42).unwrap();
    mcu.advance_to(Time::from_us(1_535)).unwrap();
    assert!(!mcu.chip.held_in_reset());
    mcu.advance_to(Time::from_ms(10)).unwrap();
    assert_eq!(mcu.read(0x4002_1060, Size::Word).unwrap() >> 30 & 1, 1);
}

/// A stack pointer, a reset vector and `b .`.
const SPIN: [u8; 12] = [0, 0x10, 0, 0x20, 9, 0, 0, 8, 0xFE, 0xE7, 0xFE, 0xE7];

/// No document names a silicon revision of the PY32F040-E.
#[test]
fn the_chip_has_no_revisions() {
    assert!(device().revision.is_none());
}

/// Datasheet V1.2 table 3-3: AF9 of PA12 is SPI1_SCK/I2S1_CK, where the
/// PY32F040 has I2S_CKIN. The same on PC9 in table 3-5.
#[test]
fn the_i2s_clock_is_on_pa12_and_pc9() {
    let chip = f0::py32f040_e().unwrap();
    for name in ["PA12", "PC9"] {
        let pad = chip.pads.iter().find(|pad| pad.name == name).unwrap();
        assert!(format!("{pad:?}").contains("I2S_CK\""), "{pad:?}");
    }
}

/// Reference manual V0.2 section 32.9.1: DBG_IDCODE is 0x0618_8061. Section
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
    let microsim_desc::Core::Arm(core) = f0::py32f040_e().unwrap().core else {
        panic!("the core is not a Cortex-M0+");
    };
    assert_eq!(core.systick.unwrap().calibration, 9000);
}

/// Reference manual V0.2 section 9.4.1: CTC_CTL0. The datasheet has no CTC.
#[test]
fn the_ctc_has_no_model() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let fault = mcu.read(0x4000_6C00, Size::Word).unwrap_err();
    assert!(fault.to_string().contains("CTC"), "{fault}");
}
