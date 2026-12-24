//! Tests of the PY32F002B's ADC.
//!
//! RM is the PY32F002B Reference Manual V1.0, DS the PY32F002B Datasheet V1.8.
//! The chip is on 3.3 V. PCLK runs at 24 MHz and the ADC's clock at 6 MHz, so
//! a cycle of it is 4 of HCLK.

use microsim_core::sim::net::Square;
use microsim_core::units::Frequency;

use super::*;
use crate::py32f002b;

/// `CKMODE` for PCLK / 4, PCLK / 2 and PCLK / 32.
const PCLK_4: u32 = 0b0010 << 28;
const PCLK_2: u32 = 0b0001 << 28;
const PCLK_32: u32 = 0b0101 << 28;
/// HCLK's cycles in a microsecond.
const US: u64 = 24;
/// The temperature sensor and VREFINT in ADC_CHSELR. RM section 13.10.8.
const TS: u32 = 1 << 8;
const REFERENCE: u32 = 1 << 9;

fn chip_with(config: Config) -> Bench {
    let mut b = Bench::with(config, ADC).enable(RCC_APBENR2, 1 << 20);
    b.mcu.set_volts(VCC);
    b.set(reg::CFGR2, PCLK_4);
    b
}

fn chip() -> Bench {
    chip_with(Config::new(py32f002b::device()))
}

/// The bench with a pin at `volts`.
fn put(b: &mut Bench, pin: &str, volts: f64) {
    let (net, gnd) = (b.mcu.pad(pin).unwrap(), b.mcu.rails.gnd);
    b.mcu.sim.add_source(net, gnd, volts);
}

/// The bench with PB1, channel 0, at 1 V and selected.
fn with_channel_0() -> Bench {
    let mut b = chip();
    put(&mut b, "PB1", 1.0);
    b.set(reg::CHSELR, 1);
    b
}

// ---- the channels ----

/// DS table 3-2 and RM figure 13-1: ADC_IN0 to ADC_IN7 are PB1, PA3, PA4, PA6,
/// PA7, PC0, PB6 and PB0.
#[test]
fn every_channel_reads_its_own_pin() {
    let mut b = chip();
    let pins = ["PB1", "PA3", "PA4", "PA6", "PA7", "PC0", "PB6", "PB0"];
    // PC0 is NRST too, and has to be high.
    let volts = [0.3, 0.6, 0.9, 1.2, 1.5, 3.2, 1.8, 2.1];
    for (pin, volts) in pins.into_iter().zip(volts) {
        put(&mut b, pin, volts);
    }
    b.set(reg::CHSELR, 0xFF).set(reg::CFGR1, WAIT).start();
    for (channel, volts) in volts.into_iter().enumerate() {
        assert_eq!(b.result(), code(volts), "channel {channel}");
    }
}

/// RM section 13.3.6: "The temperature sensor is connected to channel ADC_IN8",
/// and VREFINT to ADC_IN9. DS table 5-26: 0.76 V at 30 °C, and 2.5 mV for each
/// degree. DS table 5-27: VREFINT is 1.2 V.
#[test]
fn channels_8_and_9_are_the_temperature_sensor_and_vrefint() {
    let mut b = chip_with(Config::new(py32f002b::device()).temperature(70.0));
    b.set(reg::CHSELR, TS | REFERENCE).set(reg::CFGR1, WAIT).set(reg::SMPR, 7);
    b.set(reg::CCR, TSEN | VREFEN).wait(120 * US).start();
    assert_eq!(b.result(), code(0.86));
    assert_eq!(b.result(), code(1.2));
    assert!(b.kinds().is_empty());
}

/// DS table 5-22, tsamp_int, and table 5-26, tS_setup: an internal channel is
/// sampled for at least 20 µs. 239.5 cycles at 12 MHz are 19.96 µs.
#[test]
fn an_internal_channel_sampled_for_less_than_20_us_is_a_finding() {
    for channel in [TS, REFERENCE] {
        for (ckmode, smp, fine) in [(PCLK_4, 7, true), (PCLK_4, 6, false), (PCLK_2, 7, false)] {
            let mut b = chip_with(Config::new(py32f002b::device()).temperature(30.0));
            b.mcu.sim.allow(FindingKind::SetupTime);
            b.set(reg::CHSELR, channel).set(reg::CFGR2, ckmode).set(reg::SMPR, smp);
            b.set(reg::CCR, TSEN | VREFEN).wait(120 * US).start();
            b.result();
            assert_eq!(b.kinds().is_empty(), fine, "{channel:#x}, {ckmode:#x}, SMP {smp}");
        }
    }
}

/// RM section 13.10.8: bits 13 to 10 of ADC_CHSELR are "writable and readable,
/// and have no actual function".
#[test]
fn the_reserved_channels_do_nothing() {
    let mut b = with_channel_0();
    b.set(reg::CHSELR, 0xF << 10 | 1);
    assert_eq!(b.read(reg::CHSELR), 0xF << 10 | 1);
    b.start();
    assert_eq!(b.result(), code(1.0));
    assert_ne!(b.read(reg::ISR) & EOSEQ, 0);
    let mut b = chip();
    b.set(reg::CHSELR, 0xF << 10).set(reg::CR, ADEN).wait(32);
    assert!(b.refused(reg::CR, ADSTART).contains("no channel"));
    assert!(chip().refused(reg::CHSELR, 1 << 14).contains("a reserved bit"));
}

// ---- VREFBUF ----

/// RM section 13.10.3, `Vref_buffere`: "1: enable", with `Vrefbuff_sel` at 00
/// for 1.5 V. DS section 2.9: the reference is VREFBUF or VCC. DS table 5-28:
/// 1.485 V to 1.515 V.
#[test]
fn with_vrefbuf_on_the_full_scale_is_its_voltage() {
    for (param, full) in
        [(Param::Typical, 1.5_f64), (Param::Minimum, 1.485), (Param::Maximum, 1.515)]
    {
        let config = Config::new(py32f002b::device()).param("VREF15", param).unwrap();
        let mut b = chip_with(config);
        put(&mut b, "PB1", 1.0);
        b.set(reg::CHSELR, 1).set(reg::CR, VREFBUF_EN).wait(15 * US);
        b.set(reg::CR, VREFBUF_EN | ADEN).wait(32).set(reg::CR, VREFBUF_EN | ADSTART);
        assert_eq!(b.read(reg::CR), VREFBUF_EN | ADSTART | ADEN);
        assert_eq!(b.result(), (4095.0 / full).round() as u32);
        assert!(b.kinds().is_empty());
        // It stays on after the conversion, and a write of 0 switches it off.
        assert_eq!(b.read(reg::CR), VREFBUF_EN);
        b.set(reg::CR, 0).start();
        assert_eq!(b.result(), code(1.0));
    }
}

/// An input above the reference reads as the full scale.
#[test]
fn an_input_above_vrefbuf_reads_as_the_full_scale() {
    let mut b = chip();
    put(&mut b, "PB1", 2.0);
    b.set(reg::CHSELR, 1).set(reg::CR, VREFBUF_EN | ADEN).wait(15 * US);
    b.set(reg::CR, VREFBUF_EN | ADSTART);
    assert_eq!(b.result(), 4095);
}

/// DS table 5-28: VREFBUF takes up to 15 µs to start.
#[test]
fn a_conversion_before_vrefbuf_has_started_is_a_finding() {
    // The sampling ends 14 cycles after ADSTART.
    for (wait, fine) in [(15 * US - 14, true), (15 * US - 15, false)] {
        let mut b = with_channel_0();
        b.mcu.sim.allow(FindingKind::SetupTime);
        b.set(reg::CR, VREFBUF_EN | ADEN).wait(wait).set(reg::CR, VREFBUF_EN | ADSTART);
        b.result();
        assert_eq!(b.kinds().is_empty(), fine, "{wait} cycles");
    }
}

/// RM section 13.10.3, `Vrefbuff_sel`: "00: 1.5V. Other: reserved". DS section
/// 2.9 and table 5-28 have 2.048 V and 2.5 V too, and `py32f002b_ll_adc.h` of
/// Puya's LL driver selects them with 01 and 10.
// TODO: check on hardware.
#[test]
fn vrefbuf_has_two_more_voltages_than_the_manual() {
    for (select, symbol, volts) in
        [(1 << 6, "VREF20", [1.988, 2.048, 2.108]), (2 << 6, "VREF25", [2.425, 2.5, 2.575])]
    {
        for (param, full) in [Param::Minimum, Param::Typical, Param::Maximum].into_iter().zip(volts)
        {
            let config = Config::new(py32f002b::device()).param(symbol, param).unwrap();
            let mut b = chip_with(config);
            put(&mut b, "PB1", 1.0);
            let on = select | VREFBUF_EN;
            b.set(reg::CHSELR, 1).set(reg::CR, on).wait(15 * US);
            b.set(reg::CR, on | ADEN).wait(32).set(reg::CR, on | ADSTART);
            assert_eq!(b.result(), (4095.0_f64 / full).round() as u32);
            assert!(b.kinds().is_empty());
            assert_eq!(b.read(reg::CR), on);
        }
    }
    let text = chip().refused(reg::CR, 0b11 << 6 | VREFBUF_EN);
    assert!(text.contains("Vrefbuff_sel"), "{text}");
}

// ---- enabling and calibration ----

/// RM section 13.10.3, ADDIS: "Write 1 disables ADC", and "is only valid when
/// ADEN = 1 and ADSTART = 0".
#[test]
fn addis_disables_the_adc() {
    let mut b = with_channel_0();
    b.set(reg::CR, ADEN).set(reg::CR, ADDIS);
    assert_eq!(b.read(reg::CR), 0);
    assert!(b.refused(reg::CR, ADDIS).contains("ADDIS with ADEN clear"));
    let mut b = with_channel_0();
    b.set(reg::CFGR1, CONT).start();
    assert!(b.refused(reg::CR, ADDIS).contains("ADDIS with ADSTART set"));
}

/// RM section 13.10.10: with CALSEL at 0 a calibration that succeeds sets
/// OFFSUC, and with 1 CALSUC too. Writing 1 clears them. DS table 5-22: a
/// calibration takes 70 to 119 cycles of the ADC's clock. The model takes 119.
#[test]
fn a_calibration_reports_its_success() {
    for (calsel, flags) in [(0, OFFSUC), (CALSEL, OFFSUC | CALSUC)] {
        let mut b = chip();
        b.set(reg::CCSR, calsel).set(reg::CR, ADCAL).wait(119 * 4 - 1);
        assert_eq!((b.read(reg::CR), b.read(reg::CCSR)), (ADCAL, CALON | calsel));
        b.wait(1);
        assert_eq!((b.read(reg::CR), b.read(reg::CCSR)), (0, flags | calsel));
        b.set(reg::CCSR, calsel | OFFSUC);
        assert_eq!(b.read(reg::CCSR), flags & !OFFSUC | calsel);
        b.set(reg::CR, ADCAL);
        assert_eq!(b.read(reg::CCSR), CALON | calsel, "a new one starts without flags");
    }
}

/// DS table 5-22: fADC is 0.8 MHz to 12 MHz, or to 6 MHz with VCC below 2.3 V.
#[test]
fn a_clock_outside_the_datasheets_range_is_a_finding() {
    let cases = [
        (24, PCLK_2, VCC, true),
        (24, 0, VCC, false),
        (24, PCLK_2, 2.2, false),
        (24, PCLK_4, 2.2, true),
        (24, PCLK_32, VCC, false),
        // 0.875 MHz, from 28 MHz over 32, is out of reach of HCLK, so 14 over
        // 16.
        (14, 0b0100 << 28, VCC, true),
        (12, 0b0100 << 28, VCC, false),
    ];
    for (mhz, ckmode, vcc, fine) in cases {
        let mut b = with_channel_0();
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        if mhz != 24 {
            // The clock comes in on PA6: HSEEN, and SW for the HSE.
            let outside = b.mcu.sim.add_component("clock", None);
            let (net, rails) = (b.mcu.pad("PA6").unwrap(), b.mcu.rails);
            b.mcu.sim.set_rails(outside, rails);
            let driver = b.mcu.sim.nets_mut().add_driver(net, outside, Electrical::PLACEHOLDER);
            let clock = Square::new(Frequency::from_hz(mhz * 1_000_000), Time::ZERO);
            b.mcu.drive(driver, Drive::Clock(clock));
            b.or(0x4002_1000, 1 << 18).or(0x4002_1008, 0b001);
            let later = b.mcu.now() + Time::from_us(10);
            b.mcu.advance_to(later).unwrap();
        }
        b.mcu.set_volts(vcc);
        b.set(reg::CFGR2, ckmode).start();
        assert_eq!(b.kinds().is_empty(), fine, "{mhz} MHz, CKMODE {ckmode:#x}, {vcc} V");
    }
}

// ---- what AN1065 says of the others, which it does not of this chip ----

/// AN1065 is about the PY32F030, the PY32F003 and the PY32F002A. RM section
/// 13.3.9: "To convert a single channel, program a sequence with a length of
/// 1".
#[test]
fn channel_0_alone_can_be_converted_again_and_again() {
    let mut b = with_channel_0();
    b.set(reg::CFGR1, CONT).start();
    for _ in 0..3 {
        assert_eq!(b.result(), code(1.0));
    }
    let mut b = with_channel_0();
    b.set(reg::CFGR1, CONT).set(reg::CR, ADEN).set(reg::CFGR1, 0);
    assert_eq!(b.read(reg::CFGR1), 0);
}

/// RM section 13.3.5: "ADC_CHSELR is written with ADEN = 0 and ADSTART = 0".
#[test]
fn the_channels_are_locked_with_aden_set() {
    let mut b = with_channel_0();
    assert!(b.set(reg::CR, ADEN).refused(reg::CHSELR, 2).contains("channels with ADEN set"));
}

/// RM section 13.10.4, AWDCH: "ADC analog input channel 0 does not support
/// single channel analog watchdog function". The same table has 0000 as
/// "channel 1" and 1001 as "channel 10", which the model takes as counted from
/// 1, as there is no channel 10.
#[test]
fn the_watchdog_watches_one_channel_but_not_channel_0() {
    let mut b = with_channel_0();
    b.set(reg::CFGR1, AWDEN | AWDSGL).set(reg::CR, ADEN).wait(32);
    assert!(b.refused(reg::CR, ADSTART).contains("watchdog on channel 0 alone"));
    for (channel, flagged) in [(1, true), (2, false)] {
        let mut b = chip();
        put(&mut b, "PA3", 2.0);
        put(&mut b, "PA4", 1.0);
        b.set(reg::CHSELR, 0b110).set(reg::TR, code(1.5) << 16);
        b.set(reg::CFGR1, AWDEN | AWDSGL | channel << 26 | OVRMOD).start();
        b.until(EOSEQ);
        assert_eq!(b.read(reg::ISR) & AWD != 0, flagged, "AWDCH {channel}");
    }
    let text = chip().refused(reg::CFGR1, AWDEN | AWDSGL | 10 << 26);
    assert!(text.contains("a reserved channel in AWDCH"), "{text}");
}

// ---- what the chip lacks ----

/// RM section 13.10.4: ADC_CFGR1 has no DMAEN and DMACFG, and EXTSEL only
/// TIM1's TRGO and channel 4. RM section 13.10.10: CALSET and CALBYP are for
/// calibration factors in registers that the manual does not have.
#[test]
fn what_the_adc_lacks_is_a_fault() {
    let cases = [
        (reg::CFGR1, DMAEN, "this chip lacks"),
        (reg::CFGR1, DMACFG, "this chip lacks"),
        (reg::CFGR1, EXTEN_RISING | EXTSEL_TIM3_TRGO, "a reserved hardware trigger"),
        (reg::CCSR, 1 << 14, "CALBYP"),
        (reg::CCSR, 1 << 15, "CALSET"),
        (reg::CR, 1 << 3, "a reserved bit"),
    ];
    for (offset, value, why) in cases {
        let text = chip().refused(offset, value);
        assert!(text.contains(why), "{offset:#x}, {value:#x}: {text}");
    }
    chip().set(reg::CFGR1, EXTEN_RISING | EXTSEL_TIM1_TRGO);
}

// ---- the factory's words ----

/// RM table 4-4: 0x1FFF_0020 has "1.2 Vrefint" and 0x1FFF_002C "1.5 Vrefbuf",
/// each in "the upper 16 bits". DS section 5.3.17: "0x1501 from address
/// 0x1FFF002E indicates a reference voltage precise value of 1.501 V", with
/// those at 2.048 V and 2.5 V at 0x1FFF_0032 and 0x1FFF_0036, which the manual
/// has as reserved.
#[test]
fn the_factory_words_have_the_references_in_bcd() {
    let mut b = chip();
    for (address, value) in F002B_FACTORY {
        assert_eq!(b.mcu.read(address, Size::Word), Ok(value), "{address:#x}");
    }
    let config = Config::new(py32f002b::device()).param("VREF15", "1.501 V").unwrap();
    let config = config.param("VREF20", "2 V").unwrap().param("VREF25", "2.543 V").unwrap();
    let mut b = chip_with(config.param("VREFINT", "1.17 V").unwrap());
    assert_eq!(b.mcu.read(0x1FFF_002E, Size::Half), Ok(0x1501));
    assert_eq!(b.mcu.read(0x1FFF_0022, Size::Half), Ok(0x1170));
    assert_eq!(b.mcu.read(0x1FFF_0032, Size::Half), Ok(0x2000));
    assert_eq!(b.mcu.read(0x1FFF_0036, Size::Half), Ok(0x2543));
}

/// RM section 13.8 has the temperature sensor's words at 0x1FFF_0F14 and
/// 0x1FFF_0F18, which RM table 3-2 has as reserved. RM section 4.5.9 has the
/// trim of VREFBUF at 0x1FFF_014C, for bits of ADC_CR that section 13.10.3 does
/// not have.
#[test]
fn words_that_the_manual_contradicts_itself_on_are_faults() {
    for address in [0x1FFF_0F14, 0x1FFF_0F18, 0x1FFF_014C] {
        assert!(chip().mcu.read(address, Size::Word).is_err(), "{address:#x}");
    }
}
