//! Tests of the PY32F032 as a chip. "Reference manual" is the PY32F032
//! Reference Manual (Chinese) V0.3 and "datasheet" the PY32F032 Datasheet
//! V0.11.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::units::Frequency;
use microsim_desc::Limits;
use microsim_loader::Segment;

use super::*;

/// A stack pointer, a reset vector and `b .`.
const SPIN: [u8; 12] = [0, 0x10, 0, 0x20, 9, 0, 0, 8, 0xFE, 0xE7, 0xFE, 0xE7];

/// A chip that spins.
fn spinning() -> Standalone {
    let config = Config::new(device()).params(Param::Typical).skip_start_up();
    let mut mcu = Standalone::new(config).unwrap();
    mcu.load(&[Segment { addr: 0x0800_0000, data: SPIN.to_vec() }]).unwrap();
    mcu
}

/// Every part in the description builds into a chip.
#[test]
fn every_part_can_be_built() {
    for listed in f0::py32f032().unwrap().parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}: {}", listed.name, built.err().unwrap());
    }
}

/// Datasheet table 1-1: the parts have 32 or 64 Kbytes of flash, by the 6 or
/// the 8 in their names, with 8 Kbytes of SRAM. Reference manual section 3.2:
/// flash is at 0x0800_0000 and SRAM at 0x2000_0000.
#[test]
fn a_part_has_the_memory_of_its_name() {
    for listed in f0::py32f032().unwrap().parts {
        let part = part(&listed.name).unwrap();
        let kbytes = if listed.name.contains(['6']) { 32 } else { 64 };
        let expected = ((0x0800_0000, kbytes << 10), (0x2000_0000, 8 << 10));
        assert_eq!((part.flash, part.ram), expected, "{}", listed.name);
    }
}

/// Datasheet table 3-2: the reset pin is PF2-NRST. Reference manual section
/// 4.3.1: the production value of the user options has NRST_MODE at 0, IWDG_SW
/// at 1, BOR_EN at 0, SWD_MODE at 0 and nBOOT1 at 1.
#[test]
fn pf2_is_the_reset_pin_and_the_brown_out_reset_is_off_as_shipped() {
    assert_eq!(device().nrst.as_deref(), Some("PF2"));
    let config = Config::new(device());
    for (option, value) in [
        ("RDP", 0xAA),
        ("NRST_MODE", 0),
        ("IWDG_SW", 1),
        ("WWDG_SW", 1),
        ("BOR_EN", 0),
        ("SWD_MODE", 0),
        ("BOOT_LOCK", 0),
        ("NBOOT1", 1),
    ] {
        assert_eq!(config.option_value(option), value, "{option}");
    }
}

/// Datasheet table 5-9: tRSTTEMPO is 4.0 ms typical and 7.5 ms at most.
#[test]
fn the_reset_time_is_4_ms_typical_and_7_5_ms_at_most() {
    let (typical, maximum) = (Some(Time::from_us(4000)), Some(Time::from_us(7500)));
    assert_eq!(device().temporization, Limits { minimum: None, typical, maximum });
}

/// Datasheet table 5-19: fLSI is 32.768 kHz and tStab(LSI) 100 us, typical.
/// Table 5-18: tStab(HSI) is 5 us.
#[test]
fn the_oscillators_are_as_tables_5_18_and_5_19_have_them() {
    assert_eq!(device().lsi_frequency.typical, Some(Frequency::from_hz(32_768)));
    assert_eq!(device().lsi_start_up.typical, Some(Time::from_us(100)));
    assert_eq!(device().hsi_start_up.typical, Some(Time::from_us(5)));
}

/// Reference manual section 13.2: CRC-32 of the polynomial 0x04C1_1DB7, from
/// 0xFFFF_FFFF. CRCEN is bit 12 of RCC_AHBENR.
#[test]
fn the_crc_is_of_the_ethernet_polynomial() {
    let mut mcu = spinning();
    let clocked = mcu.read(0x4002_1038, Size::Word).unwrap();
    mcu.write(0x4002_1038, Size::Word, clocked | 1 << 12).unwrap();
    mcu.write(0x4002_3000, Size::Word, 0).unwrap();
    mcu.advance_to(Time::from_us(10)).unwrap();
    // The CRC of four bytes of 0 in the manner of the unit, most significant
    // bit first and without a final inversion.
    assert_eq!(mcu.read(0x4002_3000, Size::Word), Ok(0xC704_DD7B));
}

/// Reference manual section 24.3: tWWDG = tPCLK x 4096 x 2^WDGTB x (T[5:0] +
/// 1). PCLK is 8 MHz, so T at 0x42 gives 1.536 ms. Section 8.7.19: WWDGRSTF is
/// bit 30 of RCC_CSR.
#[test]
fn the_window_watchdog_resets_the_chip() {
    let mut mcu = spinning();
    mcu.write(0x4002_103C, Size::Word, 1 << 11).unwrap();
    mcu.write(0x4000_2C00, Size::Word, 1 << 7 | 0x42).unwrap();
    mcu.advance_to(Time::from_us(1_535)).unwrap();
    assert!(!mcu.chip.held_in_reset());
    mcu.advance_to(Time::from_ms(10)).unwrap();
    assert_eq!(mcu.read(0x4002_1060, Size::Word).unwrap() >> 30 & 1, 1);
}

/// Reference manual section 32.9.1 has DBG_IDCODE without a value.
#[test]
fn dbg_idcode_is_a_fault() {
    let mut mcu = spinning();
    mcu.write(0x4002_103C, Size::Word, 1 << 27).unwrap();
    let fault = mcu.read(0x4001_5800, Size::Word).unwrap_err();
    assert!(fault.to_string().contains("IDCODE"), "{fault}");
}

/// Reference manual section 12.1.2: the SysTick calibration value is 6000.
#[test]
fn the_systick_calibration_value_is_6000() {
    let microsim_desc::Core::Arm(core) = f0::py32f032().unwrap().core else {
        panic!("the core is not a Cortex-M0+");
    };
    assert_eq!(core.systick.unwrap().calibration, 6000);
}
