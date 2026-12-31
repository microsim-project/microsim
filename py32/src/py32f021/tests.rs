//! Tests of the PY32F021 as a chip. "Reference manual" is the PY32F021
//! Reference Manual (Chinese) V0.5 and "datasheet" the PY32F021 Datasheet
//! (Chinese) V0.5.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_core::sim::net::Element;
use microsim_core::units::{Frequency, Resistance, Voltage};
use microsim_desc::{Limits, Thresholds};
use microsim_loader::Segment;

use super::*;

/// A stack pointer, a reset vector and `b .`.
const SPIN: [u8; 12] = [0, 0x10, 0, 0x20, 9, 0, 0, 8, 0xFE, 0xE7, 0xFE, 0xE7];

/// Every part in the description builds into a chip.
#[test]
fn every_part_can_be_built() {
    for listed in f0::py32f021().unwrap().parts {
        let part = part(&listed.name).unwrap_or_else(|error| panic!("{error}"));
        let built = Standalone::new(Config::new(Box::leak(Box::new(part))));
        assert!(built.is_ok(), "{}: {}", listed.name, built.err().unwrap());
    }
}

/// Datasheet table 1-1: 64 Kbytes of flash with 8 Kbytes of SRAM. Reference
/// manual section 3.2: flash is at 0x0800_0000 and SRAM at 0x2000_0000.
#[test]
fn every_part_has_64_kb_of_flash_and_8_kb_of_sram() {
    for listed in f0::py32f021().unwrap().parts {
        let part = part(&listed.name).unwrap();
        let expected = ((0x0800_0000, 64 << 10), (0x2000_0000, 8 << 10));
        assert_eq!((part.flash, part.ram), expected, "{}", listed.name);
    }
}

/// Datasheet figure 3-1 and table 3-2: the QFN28 has no PA11, PA12 and PF4, and
/// no pin of PB8 on.
#[test]
fn the_part_has_only_the_pins_of_its_pinout() {
    let mut expected: Vec<_> = (0..=10).chain(13..=15).map(|pin| format!("PA{pin}")).collect();
    expected.extend((0..=7).map(|pin| format!("PB{pin}")));
    expected.extend([0, 1, 2, 3, 7].map(|pin| format!("PF{pin}")));
    let mut pins = device().pins.clone();
    pins.sort_unstable();
    expected.sort_unstable();
    assert_eq!(pins, expected);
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

/// Datasheet table 3-2: OSC_IN and OSC_OUT are on PF0 and PF1, and no pin is
/// OSC32_IN or OSC32_OUT.
#[test]
fn only_the_hse_has_pins() {
    assert_eq!(device().hse_pins.clone().unwrap(), ["PF0", "PF1"]);
    assert!(device().lse_pins.is_none());
}

/// Datasheet table 5-6: the reset time tRSTTEMPO is 4.0 ms typical and 7.5 ms
/// at most.
#[test]
fn the_reset_time_is_4_ms_typical_and_7_5_ms_at_most() {
    let (typical, maximum) = (Some(Time::from_us(4000)), Some(Time::from_us(7500)));
    let expected = Limits { minimum: None, typical, maximum };
    assert_eq!(device().temporization, expected);
}

/// Datasheet table 5-14: fLSI is within 3% of 32.768 kHz at 25 °C, and drifts
/// by up to 10% over temperature. tStab(LSI) is 150 µs typical.
#[test]
fn the_lsi_is_as_table_5_14_has_it() {
    let hz = |hz| Some(Frequency::from_hz(hz));
    let expected = Limits { minimum: hz(28_606), typical: hz(32_768), maximum: hz(37_126) };
    assert_eq!(device().lsi_frequency, expected);
    let typical = Some(Time::from_us(150));
    assert_eq!(device().lsi_start_up, Limits { minimum: None, typical, maximum: None });
}

/// Datasheet table 5-13: tStab(HSI) is 2 µs typical and 4 µs at most.
#[test]
fn the_hsi_starts_in_2_us() {
    let (typical, maximum) = (Some(Time::from_us(2)), Some(Time::from_us(4)));
    assert_eq!(device().hsi_start_up, Limits { minimum: None, typical, maximum });
}

/// Datasheet table 5-4: VCC is 2.0 to 3.6 V.
#[test]
fn the_supply_is_2_0_to_3_6_v() {
    let supplies = f0::py32f021().unwrap().supplies;
    let supply = supplies.iter().find(|supply| supply.name == "VCC").unwrap();
    let (minimum, maximum) = (Some(Voltage::from_mv(2_000)), Some(Voltage::from_mv(3_600)));
    assert_eq!(supply.range, Some(Limits { minimum, typical: None, maximum }));
}

/// Datasheet table 5-22: NRST reads low up to 0.2 VCC, and high from 0.7 VCC.
/// Table 5-20: an I/O reads low up to 0.3 VCC.
#[test]
fn nrst_has_a_lower_threshold_than_the_other_pads() {
    let chip = f0::py32f021().unwrap();
    let factors = |levels: &[Thresholds]| (levels[0].low.of_vcc, levels[0].high.of_vcc);
    assert_eq!(factors(&chip.signal_thresholds["NRST"]), (0.2, 0.7));
    assert_eq!(factors(&chip.thresholds), (0.3, 0.7));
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

/// Reference manual section 29: the divider, as on the PY32F040. Section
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

/// Reference manual section 24.3.5: tWWDG = tPCLK × 4096 × 2^WDGTB × (T[5:0] +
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

/// No document names a silicon revision of the PY32F021.
#[test]
fn the_chip_has_no_revisions() {
    assert!(device().revision.is_none());
}

/// Reference manual section 31.9.1 has DBG_IDCODE without a value.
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
    let microsim_desc::Core::Arm(core) = f0::py32f021().unwrap().core else {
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

/// Datasheet table 5-21: a COM_L I/O with EHS set sinks 80 mA at 0.7 V at most
/// with VCC at 3.3 V, which are 8.75 Ω, and any other I/O 8 mA at 0.4 V, which
/// are 50 Ω. Reference manual section 10.1.7: PA_EHS, bits 14 and 13 of
/// SYSCFG_IOCFG, are for PA15 and PA0, and PB_EHS, bits 21 to 16, for PB7 to
/// PB2.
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
        assert_eq!(sinks_through(pad, port, 1 << bit), 8.75, "{pad}");
        assert_eq!(sinks_through(pad, port, 0x003F_6000 & !(1 << bit)), 50.0, "{pad}");
    }
}
