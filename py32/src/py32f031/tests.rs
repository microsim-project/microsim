//! Tests of the PY32F031 as a chip. "Reference manual" is the PY32F031
//! Reference Manual V0.6 and "datasheet" the PY32F031 Datasheet V1.1.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Element;
use microsim_core::units::{Frequency, Resistance};
use microsim_desc::Limits;
use microsim_loader::Segment;

use super::*;

/// A stack pointer, a reset vector and `b .`.
const SPIN: [u8; 12] = [0, 0x10, 0, 0x20, 9, 0, 0, 8, 0xFE, 0xE7, 0xFE, 0xE7];

/// Every part in the description builds into a chip.
#[test]
fn every_part_can_be_built() {
    for listed in f0::py32f031().unwrap().parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}: {}", listed.name, built.err().unwrap());
    }
}

/// Datasheet table 1-1: 64 Kbytes of flash with 8 Kbytes of SRAM. Reference
/// manual section 3.2: flash is at 0x0800_0000 and SRAM at 0x2000_0000.
#[test]
fn every_part_has_64_kb_of_flash_and_8_kb_of_sram() {
    for listed in f0::py32f031().unwrap().parts {
        let part = part(&listed.name).unwrap();
        let expected = ((0x0800_0000, 64 << 10), (0x2000_0000, 8 << 10));
        assert_eq!((part.flash, part.ram), expected, "{}", listed.name);
    }
}

/// Datasheet table 3-2 and figures 3-1 to 3-10: the TSSOP20 has PB5 and no PF0,
/// and the LGA20 PF0 and no PB5.
#[test]
fn a_part_has_only_the_pins_of_its_pinout() {
    let (tssop, lga) = (part("PY32F031F18P6").unwrap(), part("PY32F031F28L7").unwrap());
    let has = |part: &Description, pad: &str| part.pins.iter().any(|pin| pin == pad);
    assert!(has(&tssop, "PB5") && !has(&tssop, "PF0"));
    assert!(!has(&lga, "PB5") && has(&lga, "PF0"));
}

/// Datasheet table 3-2: pin PF2-NRST. Reference manual section 4.4.1: the
/// production value of the user options is 0x4755_B8AA, whose lower half has
/// NRST_MODE, bit 14, at 0, and IWDG_SW, bit 12, at 1. That of the brown-out
/// reset's is 0xFFFF_0000, with BOR_EN, bit 0, at 0.
#[test]
fn pf2_is_the_reset_pin_and_the_brown_out_reset_is_off_as_shipped() {
    assert_eq!(device().nrst.as_deref(), Some("PF2"));
    let config = Config::new(device());
    assert_eq!(config.option_value("NRST_MODE"), 0);
    assert_eq!(config.option_value("IWDG_SW"), 1);
    assert_eq!(config.option_value("RDP"), 0xAA);
    assert_eq!(config.option_value("BOR_EN"), 0);
}

/// Datasheet table 3-2: OSC_IN and OSC_OUT are on PF0 and PF1, OSC32_IN and
/// OSC32_OUT on PF10 and PF11.
#[test]
fn the_crystals_are_on_their_pins() {
    let pads = |pads: &Option<[String; 2]>| pads.clone().unwrap();
    assert_eq!(pads(&device().hse_pins), ["PF0", "PF1"]);
    assert_eq!(pads(&device().lse_pins), ["PF10", "PF11"]);
}

/// Datasheet table 5-6: the reset time tRSTTEMPO is 4.0 ms typical and 7.5 ms
/// at most.
#[test]
fn the_reset_time_is_4_ms_typical_and_7_5_ms_at_most() {
    let (typical, maximum) = (Some(Time::from_us(4000)), Some(Time::from_us(7500)));
    let expected = Limits { minimum: None, typical, maximum };
    assert_eq!(device().temporization, expected);
}

/// Datasheet table 5-18: fLSI is within 3% of 32.768 kHz at 25 °C, and drifts
/// by up to 18% over temperature. tStab(LSI) is 150 µs typical.
#[test]
fn the_lsi_is_as_table_5_18_has_it() {
    let hz = |hz| Some(Frequency::from_hz(hz));
    let expected = Limits { minimum: hz(26_063), typical: hz(32_768), maximum: hz(39_826) };
    assert_eq!(device().lsi_frequency, expected);
    let typical = Some(Time::from_us(150));
    assert_eq!(device().lsi_start_up, Limits { minimum: None, typical, maximum: None });
}

/// A peripheral without a model faults, by its name and its register's.
#[test]
fn a_peripheral_without_a_model_faults() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    // Reference manual section 2.2.1: the LCD's registers.
    let fault = mcu.read(0x4000_2400, Size::Word).unwrap_err();
    assert!(fault.to_string().contains("LCD"), "{fault}");
}

/// Reference manual section 13.2: CRC-32 of the polynomial 0x04C1_1DB7, from
/// 0xFFFF_FFFF. Section 8.6.14: CRCEN is bit 12 of RCC_AHBENR.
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

/// Reference manual section 30: the divider, as on the PY32F040. Section
/// 8.6.14: DIVEN is bit 24 of RCC_AHBENR.
#[test]
fn the_divider_divides() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let clocked = mcu.read(0x4002_1038, Size::Word).unwrap();
    mcu.write(0x4002_1038, Size::Word, clocked | 1 << 24).unwrap();
    mcu.load(&[Segment { addr: 0x0800_0000, data: SPIN.to_vec() }]).unwrap();
    for (offset, value) in [(0x00, 100), (0x04, 7)] {
        mcu.write(0x4002_3800 + offset, Size::Word, value).unwrap();
    }
    mcu.advance_to(Time::from_us(10)).unwrap();
    let results = [0x08, 0x0C].map(|offset| mcu.read(0x4002_3800 + offset, Size::Word));
    assert_eq!(results, [Ok(14), Ok(2)]);
}

/// Reference manual section 26.3.5: tWWDG = tPCLK × 4096 × 2^WDGTB × (T[5:0] +
/// 1). PCLK is 8 MHz, so T at 0x42 gives 1.536 ms. Section 8.6.19: WWDGRSTF is
/// bit 30 of RCC_CSR.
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

/// No document names a silicon revision of the PY32F031.
#[test]
fn the_chip_has_no_revisions() {
    assert!(device().revision.is_none());
}

/// Reference manual section 32.9.1 has DBG_IDCODE without a value.
#[test]
fn dbg_idcode_is_a_fault() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.write(0x4002_103C, Size::Word, 1 << 27).unwrap();
    let fault = mcu.read(0x4001_5800, Size::Word).unwrap_err();
    assert!(fault.to_string().contains("IDCODE"), "{fault}");
}

/// Reference manual section 12.1.2: the SysTick calibration value is 6000.
#[test]
fn the_systick_calibration_value_is_6000() {
    let microsim_desc::Core::Arm(core) = f0::py32f031().unwrap().core else {
        panic!("the core is not a Cortex-M0+");
    };
    assert_eq!(core.systick.unwrap().calibration, 6000);
}

/// The resistance in ohms, to a hundredth, that `pad` sinks through as an
/// output at 0 with `iocfg` in SYSCFG_IOCFG. Its port is at `port`.
fn sinks_through(pad: &str, port: u32, iocfg: u32) -> f64 {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.volts_set(3.3);
    let (net, rails) = (mcu.pad(pad).unwrap(), mcu.rails);
    let mut r1 = mcu.sim.component_build("R1", None).on(rails);
    let resistance = Resistance::from_ohms(100);
    r1.element_add(Element::Resistor { ends: [rails.vcc, net], resistance });
    mcu.write(0x4002_1034, Size::Word, 0b11).unwrap(); // RCC_IOPENR
    mcu.write(0x4002_1040, Size::Word, 1).unwrap(); // RCC_APBENR2: SYSCFG
    mcu.write(0x4001_001C, Size::Word, iocfg).unwrap();
    let pin: u32 = pad[2..].parse().unwrap();
    let moder = mcu.read(port, Size::Word).unwrap() & !(0b11 << (2 * pin));
    mcu.write(port, Size::Word, moder | 0b01 << (2 * pin)).unwrap();
    let [at, vcc] = [net, rails.vcc].map(|net| mcu.sim.voltage(net, rails.gnd).unwrap());
    (10_000.0 * at / (vcc - at)).round() / 100.0
}

/// Datasheet table 5-25: a COM_L I/O with EHS set sinks 80 mA at 0.8 V at most,
/// which are 10 Ω, and any other I/O 8 mA at 0.4 V, which are 50 Ω. Reference
/// manual section 10.1.7: PA_EHS, bits 14 and 13 of SYSCFG_IOCFG, are for PA15
/// and PA0, and PB_EHS, bits 21 to 16, for PB7 to PB2.
#[test]
fn ehs_has_a_com_l_pin_sink_more() {
    const GPIOA: u32 = 0x5000_0000;
    const GPIOB: u32 = 0x5000_0400;
    for (pad, port, bit) in [
        ("PA0", GPIOA, 13),
        ("PA15", GPIOA, 14),
        ("PB2", GPIOB, 16),
        ("PB3", GPIOB, 17),
        ("PB4", GPIOB, 18),
        ("PB5", GPIOB, 19),
        ("PB6", GPIOB, 20),
        ("PB7", GPIOB, 21),
    ] {
        assert_eq!(sinks_through(pad, port, 1 << bit), 10.0, "{pad}");
        assert_eq!(sinks_through(pad, port, 0x003F_6000 & !(1 << bit)), 50.0, "{pad}");
    }
}
