//! What the pins drive through and may carry, measured at the pins.

use microsim_core::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;

#[cfg(feature = "stm32u5")]
use crate::stm32u545;
use crate::{Config, Description, Standalone, stm32c031, stm32f303, stm32g071};

/// GPIOA of the STM32C031 and the STM32G071. The other ports follow it, and
/// each has its MODER, its ODR and its BSRR at these offsets: RM0490 rev 6
/// table 5 and section 7.4, RM0444 rev 6 table 7 and section 7.4.
const GPIOA: u32 = 0x5000_0000;
const PORT_SIZE: u32 = 0x400;
const MODER: u32 = 0x00;
const ODR: u32 = 0x14;

/// The chip that `config` builds, with a supply of `volts` and `pin`, such as
/// `"PA0"`, driven high, or low, with a resistor of `load` ohms to the other
/// rail.
fn loaded(config: Config, volts: f64, pin: &str, high: bool, load: u64) -> Standalone {
    let mut mcu = Standalone::new(config.skip_start_up()).unwrap();
    mcu.volts_set(volts);
    mcu.sim.allow(FindingKind::Overcurrent);
    let (net, rails) = (mcu.pad(pin).unwrap(), mcu.rails);
    let ends = [net, if high { rails.gnd } else { rails.vcc }];
    let resistance = Resistance::from_ohms(load);
    let mut r1 = mcu.sim.component_build("R1", None).on(rails);
    r1.element_add(Element::Resistor { ends, resistance });
    let port = u32::from(pin.as_bytes()[1] - b'A');
    let bit: u32 = pin[2..].parse().unwrap();
    let gpio = GPIOA + PORT_SIZE * port;
    mcu.write(0x4002_1034, Size::Word, 1 << port).unwrap(); // IOPENR
    mcu.write(gpio + ODR, Size::Word, u32::from(high) << bit).unwrap();
    let moder = mcu.read(gpio + MODER, Size::Word).unwrap();
    let output = moder & !(0b11 << (2 * bit)) | 0b01 << (2 * bit);
    mcu.write(gpio + MODER, Size::Word, output).unwrap();
    mcu
}

/// The resistances in ohms, to a tenth, that `pin` drives low and high through.
fn measured(config: &Config, volts: f64, pin: &str) -> [f64; 2] {
    [false, true].map(|high| {
        let mcu = loaded(config.clone(), volts, pin, high, 1_000);
        let above = |net| mcu.sim.voltage(net, mcu.rails.gnd).unwrap();
        let (at, vdd) = (above(mcu.pad(pin).unwrap()), above(mcu.rails.vcc));
        let across_pin = if high { vdd - at } else { at };
        (10_000.0 * across_pin / (vdd - across_pin)).round() / 10.0
    })
}

/// DS13867 rev 4 table 51: 0.4 V with 8 mA from 2.7 V, and 0.45 V with 4 mA
/// from 2.0 V.
#[test]
fn a_pin_of_the_c031_drives_through_the_resistance_of_vol_and_voh() {
    let config = Config::new(stm32c031::device());
    assert_eq!(measured(&config, 3.3, "PA0"), [50.0; 2]);
    assert_eq!(measured(&config, 2.7, "PA0"), [50.0; 2]);
    assert_eq!(measured(&config, 2.6, "PA0"), [112.5; 2]);
}

/// DS12232 rev 5 table 52: 0.4 V with 8 mA from 2.7 V, and with 3 mA below, but
/// 0.45 V for VOH. An FT_c I/O has 2 mA and 1 mA.
#[test]
fn a_pin_of_the_g071_drives_through_the_resistance_of_its_i_o_structure() {
    let config = Config::new(stm32g071::device());
    for pin in ["PA0", "PB6", "PC13"] {
        assert_eq!(measured(&config, 3.3, pin), [50.0; 2], "{pin}");
        assert_eq!(measured(&config, 1.8, pin), [133.3, 150.0], "{pin}");
    }
    for pin in ["PA8", "PB15", "PD0", "PD2"] {
        assert_eq!(measured(&config, 3.3, pin), [200.0; 2], "{pin}");
        assert_eq!(measured(&config, 1.8, pin), [400.0, 450.0], "{pin}");
    }
}

/// DocID026415 rev 5 table 67: 0.4 V with 8 mA from 2.7 V and with 6 mA from
/// 2.0 V. Table 17: 25 mA for any pin, and table 13 note 2: 3 mA for PC13 to
/// PC15, which the power switch supplies.
#[test]
fn the_f303_has_the_outputs_of_its_datasheet() {
    let outputs = &stm32f303::device().outputs;
    for (pad, source) in [("PA0", "25 mA"), ("PC13", "3 mA"), ("PC15", "3 mA")] {
        let output = outputs.of(pad).unwrap();
        let rows = output.levels.iter();
        let rows = rows.map(|row| (row.vcc, row.low_ohms().round(), row.high_ohms().unwrap()));
        let rows = rows.map(|(vcc, low, high)| (vcc, low, high.round()));
        assert_eq!(rows.collect::<Vec<_>>(), [(2.0, 67.0, 67.0), (2.7, 50.0, 50.0)], "{pad}");
        assert_eq!(output.max_sink, Some("25 mA".parse().unwrap()), "{pad}");
        assert_eq!(output.max_source, Some(source.parse().unwrap()), "{pad}");
    }
}

#[test]
fn a_test_sets_the_resistance_of_every_output_or_of_one() {
    let config = Config::new(stm32c031::device()).param("ROL", "20 ohm").unwrap();
    assert_eq!(measured(&config, 3.3, "PA0"), [20.0, 50.0]);
    let own = config.param("ROL(PA0)", "30 ohm").unwrap();
    assert_eq!(measured(&own, 3.3, "PA0"), [30.0, 50.0]);
    assert_eq!(measured(&own, 3.3, "PA1"), [20.0, 50.0]);
}

/// The most that a pin may carry: 20 mA for the STM32C031 (DS13867 rev 4 table
/// 22). 15 mA for the STM32G071, but 20 mA for an FT_f pin that sinks (DS12232
/// rev 5 table 19) and 3 mA for one of PC13 to PC15 that sources (table 52 note
/// 2). Each load has the pin carry a little more or less, at 3.3 V over its 50
/// Ω.
#[test]
fn a_pin_that_carries_more_than_its_rating_is_an_overcurrent() {
    let (c031, g071) = (stm32c031::device(), stm32g071::device());
    let cases: [(&'static Description, _, _, _, _); 9] = [
        (c031, "PA0", false, 110, true),
        (c031, "PA0", false, 120, false),
        (c031, "PA0", true, 110, true),
        (g071, "PA0", false, 165, true),
        (g071, "PA0", false, 175, false),
        (g071, "PB6", false, 120, false),
        (g071, "PB6", true, 165, true),
        (g071, "PC13", true, 1_000, true),
        (g071, "PC13", true, 1_100, false),
    ];
    for (device, pin, high, load, over) in cases {
        let mcu = loaded(Config::new(device), 3.3, pin, high, load);
        let found = mcu.sim.findings().iter().map(|finding| finding.kind);
        let expected = vec![FindingKind::Overcurrent; usize::from(over)];
        assert_eq!(found.collect::<Vec<_>>(), expected, "{pin} {high} {load}");
    }
}

/// The addresses of RCC_APBENR2 and SYSCFG_CFGR1 of the STM32C031: RM0490 rev 6
/// sections 6.4.16 and 9.1.1, and table 5. The STM32G071 has them at the same
/// addresses: RM0444 rev 6 sections 5.4.16 and 8.1.1, and table 6.
const APBENR2: u32 = 0x4002_1040;
const CFGR1: u32 = 0x4001_0000;

/// The resistance in ohms, rounded, that `pin` of an STM32C031 at `volts`
/// drives low through as an output with `cfgr1` in SYSCFG_CFGR1.
fn fast_mode_plus(volts: f64, pin: &str, cfgr1: u32) -> f64 {
    fast_mode_plus_of(stm32c031::device(), volts, pin, cfgr1)
}

/// As [`fast_mode_plus`], for a pin of `device`.
fn fast_mode_plus_of(device: &'static Description, volts: f64, pin: &str, cfgr1: u32) -> f64 {
    let mut mcu = loaded(Config::new(device), volts, pin, false, 1_000);
    mcu.write(APBENR2, Size::Word, 1).unwrap(); // SYSCFG
    mcu.write(CFGR1, Size::Word, cfgr1).unwrap();
    let above = |net| mcu.sim.voltage(net, mcu.rails.gnd).unwrap();
    let (at, vdd) = (above(mcu.pad(pin).unwrap()), above(mcu.rails.vcc));
    (1_000.0 * at / (vdd - at)).round()
}

/// DS13867 rev 4 table 51: VOLFM+ is 0.4 V with 20 mA from 2.7 V, and with 10
/// mA from 2.0 V. RM0490 rev 6 section 9.1.1: the bits of the pins are 16 to 19
/// and 22 to 24.
#[test]
fn a_pin_in_fast_mode_plus_has_a_stronger_output() {
    let pins = [("PB6", 16), ("PB7", 17), ("PB8", 18), ("PB9", 19), ("PA9", 22), ("PA10", 23)];
    for (pin, bit) in pins {
        assert_eq!(fast_mode_plus(3.3, pin, 0), 50.0, "{pin}");
        assert_eq!(fast_mode_plus(3.3, pin, 1 << bit), 20.0, "{pin}");
        assert_eq!(fast_mode_plus(2.5, pin, 1 << bit), 40.0, "{pin}");
    }
    assert_eq!(fast_mode_plus(3.3, "PB6", 1 << 17), 50.0, "the bit of another pin");
}

/// DS12232 rev 5 table 52: on the STM32G071, VOLFM+ is 0.4 V with 20 mA from
/// 2.7 V, and with 9 mA from VDD(min), where an FT_f output has 0.4 V with 8
/// mA. RM0444 rev 6 section 8.1.1: the bits of the pins are 16 to 19, 22 and
/// 23.
#[test]
fn a_pin_of_the_g071_in_fast_mode_plus_has_a_stronger_output() {
    let device = stm32g071::device();
    let pins = [("PB6", 16), ("PB7", 17), ("PB8", 18), ("PB9", 19), ("PA9", 22), ("PA10", 23)];
    for (pin, bit) in pins {
        assert_eq!(fast_mode_plus_of(device, 3.3, pin, 0), 50.0, "{pin}");
        assert_eq!(fast_mode_plus_of(device, 3.3, pin, 1 << bit), 20.0, "{pin}");
        assert_eq!(fast_mode_plus_of(device, 2.5, pin, 1 << bit), 44.0, "{pin}");
    }
    assert_eq!(fast_mode_plus_of(device, 3.3, "PB6", 1 << 17), 50.0, "the bit of another pin");
}

/// RM0490 rev 6 section 9.1.1: I2C1_FMP, bit 20, "enables I2C Fm+ driving
/// capability on I/O ports configured as I2C1 through GPIOx_AFR registers", so
/// not on an output.
#[test]
fn the_fast_mode_plus_of_an_i2c_is_that_of_the_pins_configured_as_it() {
    assert_eq!(fast_mode_plus(3.3, "PB6", 1 << 20), 50.0);
}

/// The resistance in ohms, rounded, that `pin` of port B of an STM32F303 at
/// `volts` drives low through as an output with `fmp` set in SYSCFG_CFGR1,
/// which resets to 0x7C00_0000 (RM0316 rev 10 section 12.1.1). Sections 9.4.6
/// and 9.4.7: IOPBEN is bit 18 of RCC_AHBENR, which resets to 0x14, and
/// SYSCFGEN bit 0 of RCC_APB2ENR. Section 11.4.1: MODER's 01 makes a pin an
/// output.
fn f303_fast_mode_plus(volts: f64, pin: &str, fmp: u32) -> f64 {
    let config = Config::new(stm32f303::device()).skip_start_up();
    let mut mcu = stm32f303::Standalone::new(config).unwrap();
    mcu.volts_set(volts);
    mcu.sim.allow(FindingKind::Overcurrent);
    let (net, rails) = (mcu.pad(pin).unwrap(), mcu.rails);
    let resistance = Resistance::from_ohms(1_000);
    let mut r1 = mcu.sim.component_build("R1", None).on(rails);
    r1.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
    mcu.write(0x4002_1014, Size::Word, 0x14 | 1 << 18).unwrap();
    mcu.write(0x4002_1018, Size::Word, 1).unwrap();
    mcu.write(0x4001_0000, Size::Word, 0x7C00_0000 | fmp).unwrap();
    let bit: u32 = pin[2..].parse().unwrap();
    mcu.write(0x4800_0400, Size::Word, 0x0000_0280 | 0b01 << (2 * bit)).unwrap();
    let above = |net| mcu.sim.voltage(net, mcu.rails.gnd).unwrap();
    let (at, vdd) = (above(net), above(mcu.rails.vcc));
    (1_000.0 * at / (vdd - at)).round()
}

/// DocID026415 rev 5 table 67: VOLFM+ is 0.4 V with 20 mA from 2.7 V, where a
/// standard output has 0.4 V with 8 mA. RM0316 rev 10 section 12.1.1: the bits
/// of PB6 to PB9 are 16 to 19.
#[test]
fn a_pin_of_the_f303_in_fast_mode_plus_has_a_stronger_output() {
    for (pin, bit) in [("PB6", 16), ("PB7", 17), ("PB8", 18), ("PB9", 19)] {
        assert_eq!(f303_fast_mode_plus(3.3, pin, 0), 50.0, "{pin}");
        assert_eq!(f303_fast_mode_plus(3.3, pin, 1 << bit), 20.0, "{pin}");
    }
    assert_eq!(f303_fast_mode_plus(3.3, "PB6", 1 << 17), 50.0, "the bit of another pin");
}

/// The resistance in ohms, rounded, that `pin` of port B of an STM32U545 at
/// `volts` drives low through as an output with `cfgr1` in SYSCFG_CFGR1. RM0456
/// rev 7 sections 11.8.30 and 11.8.36: GPIOBEN is bit 1 of RCC_AHB2ENR1, which
/// clocks the SRAMs too, and SYSCFGEN bit 1 of RCC_APB3ENR.
#[cfg(feature = "stm32u5")]
fn u545_fast_mode_plus(volts: f64, pin: &str, cfgr1: u32) -> f64 {
    let config = Config::new(stm32u545::device()).skip_start_up();
    let mut mcu = stm32u545::Standalone::new(config).unwrap();
    mcu.volts_set(volts);
    mcu.sim.allow(FindingKind::Overcurrent);
    let (net, rails) = (mcu.pad(pin).unwrap(), mcu.rails);
    let resistance = Resistance::from_ohms(1_000);
    let mut r1 = mcu.sim.component_build("R1", None).on(rails);
    r1.element_add(Element::Resistor { ends: [net, rails.vcc], resistance });
    let clocks = mcu.read(0x4602_0C8C, Size::Word).unwrap();
    mcu.write(0x4602_0C8C, Size::Word, clocks | 1 << 1).unwrap();
    mcu.write(0x4602_0CA8, Size::Word, 1 << 1).unwrap();
    mcu.write(0x4600_0404, Size::Word, cfgr1).unwrap();
    let bit: u32 = pin[2..].parse().unwrap();
    mcu.write(0x4202_0400, Size::Word, 0xFFFF_FEBF & !(0b10 << (2 * bit))).unwrap();
    let above = |net| mcu.sim.voltage(net, mcu.rails.gnd).unwrap();
    let (at, vdd) = (above(net), above(mcu.rails.vcc));
    (1_000.0 * at / (vdd - at)).round()
}

/// DS14216 rev 5 table 96: VOLFM+ is 0.4 V with 20 mA from 2.7 V, and with 10
/// mA from 1.58 V, where a standard output has 0.4 V with 8 mA. RM0456 rev 7
/// section 15.3.2: the bits of PB6 to PB9 are 16 to 19. The LQFP64 with SMPS
/// has no PB9 (DS14216 rev 5 table 27).
#[cfg(feature = "stm32u5")]
#[test]
fn a_pin_of_the_u545_in_fast_mode_plus_has_a_stronger_output() {
    for (pin, bit) in [("PB6", 16), ("PB7", 17), ("PB8", 18)] {
        assert_eq!(u545_fast_mode_plus(3.3, pin, 0), 50.0, "{pin}");
        assert_eq!(u545_fast_mode_plus(3.3, pin, 1 << bit), 20.0, "{pin}");
        assert_eq!(u545_fast_mode_plus(1.8, pin, 1 << bit), 40.0, "{pin}");
    }
    assert_eq!(u545_fast_mode_plus(3.3, "PB6", 1 << 17), 50.0, "the bit of another pin");
}
