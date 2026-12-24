//! Tests of the PY32F002B-C's ADC. What it shares with the PY32F002B's is
//! tested there.
//!
//! RM is the PY32F002B-C Reference Manual V1.0, DS the PY32F002B-C Datasheet
//! V1.1. The chip is on 3.3 V. PCLK runs at 24 MHz and the ADC's clock at 6
//! MHz, or on VREFBUF at 750 kHz.

use super::*;
use crate::py32f002b_c;

/// `CKMODE` for PCLK / 4, PCLK / 16, PCLK / 32 and PCLK / 64.
const PCLK_4: u32 = 0b0010 << 28;
const PCLK_16: u32 = 0b0100 << 28;
const PCLK_32: u32 = 0b0101 << 28;
const PCLK_64: u32 = 0b0110 << 28;
/// HCLK's cycles in a microsecond.
const US: u64 = 24;
/// The internal channels in ADC_CHSELR. RM section 13.4.8.
const TS: u32 = 1 << 8;
const REFERENCE: u32 = 1 << 9;
const SUPPLY: u32 = 1 << 10;
/// `Vrefbuff_sel` for 2.048 V and 2.5 V. RM section 13.4.3.
const SEL_2V048: u32 = 0b01 << 6;
const SEL_2V5: u32 = 0b10 << 6;

fn chip_with(config: Config) -> Bench {
    let mut b = Bench::with(config, ADC).enable(RCC_APBENR2, 1 << 20);
    b.mcu.set_volts(VCC);
    b.set(reg::CFGR2, PCLK_4);
    b
}

fn chip() -> Bench {
    chip_with(Config::new(py32f002b_c::device()))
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

/// Convert once with ADC_CR's VREFBUF bits as `cr`, 15 µs after they are set.
fn convert(b: &mut Bench, cr: u32) -> u32 {
    b.set(reg::CR, cr).wait(15 * US).set(reg::CR, cr | ADEN).wait(8 * 64);
    b.set(reg::CR, cr | ADSTART).result()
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

/// RM section 13.4.8: channel 8 is TS_VIN, 9 VREFINT and 10 VCC/3. Section
/// 13.3.22 has the sensor at "ADC_IN18", which the chip does not have. DS table
/// 5-27: 0.76 V at 30 °C, and 2.5 mV for each degree. DS table 5-28: VREFINT is
/// 1.2 V.
#[test]
fn channels_8_to_10_are_the_temperature_sensor_vrefint_and_a_third_of_vcc() {
    let mut b = chip_with(Config::new(py32f002b_c::device()).temperature(70.0));
    b.set(reg::CHSELR, TS | REFERENCE | SUPPLY).set(reg::CFGR1, WAIT).set(reg::SMPR, 7);
    b.set(reg::CCR, TSEN | VREFEN).wait(120 * US).start();
    assert_eq!([b.result(), b.result(), b.result()], [code(0.86), code(1.2), 1365]);
    assert!(b.kinds().is_empty());
}

/// RM section 13.4.11 has enables for the temperature sensor and VREFINT, and
/// none for VCC/3. Against VREFBUF it gives VCC.
#[test]
fn a_third_of_vcc_needs_no_enable_and_shows_vcc_on_vrefbuf() {
    for (vcc, expected) in [(3.3, 2200.0), (4.5, 3000.0)] {
        let mut b = chip();
        b.mcu.set_volts(vcc);
        b.set(reg::CHSELR, SUPPLY).set(reg::CFGR2, PCLK_32).set(reg::SMPR, 4);
        let result = convert(&mut b, SEL_2V048 | VREFBUF_EN);
        assert_eq!(result, (expected / 2048.0 / 2.0 * 4095.0_f64).round() as u32, "{vcc} V");
        assert!(b.kinds().is_empty());
    }
}

/// DS table 5-23, tsamp_int: an internal channel is sampled for at least 20 µs.
/// At 6 MHz that takes 239.5 cycles, and not 71.5.
#[test]
fn a_third_of_vcc_sampled_for_less_than_20_us_is_a_finding() {
    for (smp, fine) in [(7, true), (6, false)] {
        let mut b = chip();
        b.mcu.sim.allow(FindingKind::SetupTime);
        b.set(reg::CHSELR, SUPPLY).set(reg::SMPR, smp).start();
        b.result();
        assert_eq!(b.kinds().is_empty(), fine, "SMP {smp}");
    }
}

/// RM section 13.4.8: bits 31 to 11 of ADC_CHSELR are reserved, where the
/// PY32F002B has four that do nothing.
#[test]
fn chselr_ends_at_channel_10() {
    let mut b = chip();
    b.set(reg::CHSELR, 0x7FF);
    assert_eq!(b.read(reg::CHSELR), 0x7FF);
    for bit in 11..32 {
        assert!(chip().refused(reg::CHSELR, 1 << bit).contains("a reserved bit"), "bit {bit}");
    }
}

/// RM section 13.4.4, AWDCH: "0000: ADC analog input Channel 1" to "1001: ADC
/// analog input Channel 10", and "input channel 0 does not support single
/// channel analog watchdogs". The PY32F002B's manual has the same table without
/// having a channel 10, and the PY32F030's (V1.6 section 14.10.4) has 0000 as
/// channel 0. The model takes AWDCH as the channel's own number on all three.
// TODO: check on hardware.
#[test]
fn the_watchdog_watches_channel_10_too() {
    for (level, flagged) in [(1.0, true), (1.2, false)] {
        let mut b = chip();
        b.set(reg::CHSELR, SUPPLY).set(reg::SMPR, 7).set(reg::TR, code(level) << 16);
        b.set(reg::CFGR1, AWDEN | AWDSGL | 10 << 26).start();
        b.until(EOSEQ);
        assert_eq!(b.read(reg::ISR) & AWD != 0, flagged, "above {level} V");
    }
    let text = chip().refused(reg::CFGR1, AWDEN | AWDSGL | 11 << 26);
    assert!(text.contains("a reserved channel in AWDCH"), "{text}");
}

// ---- VREFBUF ----

/// RM section 13.4.3, `Vrefbuff_sel`: "00: 1.5 V, 01: 2.048 V, 10: 2.5 V". DS
/// table 5-29 has the limits of each.
#[test]
fn the_full_scale_is_the_selected_voltage_of_vrefbuf() {
    for (select, symbol, volts) in [
        (0, "VREF15", [1.485, 1.5, 1.515]),
        (SEL_2V048, "VREF20", [1.988, 2.048, 2.108]),
        (SEL_2V5, "VREF25", [2.425, 2.5, 2.575]),
    ] {
        for (param, full) in [Param::Minimum, Param::Typical, Param::Maximum].into_iter().zip(volts)
        {
            let config = Config::new(py32f002b_c::device()).param(symbol, param).unwrap();
            let mut b = chip_with(config);
            put(&mut b, "PB1", 1.0);
            b.set(reg::CHSELR, 1).set(reg::CFGR2, PCLK_32);
            assert_eq!(convert(&mut b, select | VREFBUF_EN), (4095.0_f64 / full).round() as u32);
            assert_eq!(b.read(reg::CR), select | VREFBUF_EN);
            assert!(b.kinds().is_empty());
        }
    }
    // Without VREFBUF_EN the selection does nothing.
    let mut b = with_channel_0();
    assert_eq!(convert(&mut b, SEL_2V5), code(1.0));
    assert!(chip().refused(reg::CR, 0b11 << 6).contains("Vrefbuff_sel"));
}

/// DS table 5-29: VREFBUF takes up to 15 µs to start. The model has a change of
/// its voltage take as long.
#[test]
fn a_conversion_within_15_us_of_a_new_voltage_is_a_finding() {
    // The sampling ends 3.5 cycles of 32 after ADSTART.
    for (wait, fine) in [(15 * US - 112, true), (15 * US - 113, false)] {
        let mut b = with_channel_0();
        b.mcu.sim.allow(FindingKind::SetupTime);
        b.mcu.sim.allow(FindingKind::Busy);
        b.set(reg::CFGR2, PCLK_32).set(reg::CR, VREFBUF_EN | ADEN).wait(20 * US);
        b.set(reg::CR, SEL_2V5 | VREFBUF_EN).wait(wait);
        b.set(reg::CR, SEL_2V5 | VREFBUF_EN | ADSTART).result();
        assert_eq!(b.kinds().is_empty(), fine, "{wait} cycles");
    }
}

/// VREFBUF is made from VCC. DS table 5-29 has it with VCC at 3.3 V alone.
#[test]
fn vrefbuf_with_vcc_no_higher_than_it_is_a_fault() {
    let mut b = with_channel_0();
    b.mcu.set_volts(2.5);
    b.set(reg::CFGR2, PCLK_32).set(reg::CR, SEL_2V5 | VREFBUF_EN | ADEN).wait(20 * US);
    b.set(reg::CR, SEL_2V5 | VREFBUF_EN | ADSTART);
    let later = b.mcu.now() + Time::from_us(20);
    let text = b.mcu.advance_to(later).unwrap_err().to_string();
    assert!(text.contains("VCC no higher than it"), "{text}");
}

/// DS table 5-23: fADC is 0.375 to 0.75 MHz on VREFBUF, and 0.8 to 12 MHz on
/// VCC.
#[test]
fn the_adcs_clock_has_a_range_of_its_own_on_vrefbuf() {
    for (cr, ckmode, fine) in [
        (VREFBUF_EN, PCLK_64, true),
        (VREFBUF_EN, PCLK_32, true),
        (VREFBUF_EN, PCLK_16, false),
        (0, PCLK_32, false),
        (0, PCLK_16, true),
    ] {
        let mut b = with_channel_0();
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        b.set(reg::CFGR2, ckmode);
        convert(&mut b, cr);
        assert_eq!(b.kinds().is_empty(), fine, "ADC_CR {cr:#x}, CKMODE {ckmode:#x}");
    }
}

// ---- calibration ----

/// RM section 13.4.10, CALBYP: "When ADCAL is 0, the software writes 1 to 1.
/// When ADCAL is active or ADSTART is active, the hardware is set to 0". Its
/// type, `RC_W1`, has writing 1 clear it instead.
// TODO: check on hardware which holds.
#[test]
fn calbyp_is_set_by_software_and_cleared_as_the_adc_starts() {
    let mut b = with_channel_0();
    b.set(reg::CCSR, CALBYP).set(reg::CCSR, 0);
    assert_eq!(b.read(reg::CCSR), CALBYP);
    b.set(reg::CR, ADCAL);
    assert_eq!(b.read(reg::CCSR), CALON);
    b.wait(119 * 4 + 16).set(reg::CCSR, CALBYP).set(reg::CR, ADEN).wait(32);
    assert_eq!(b.read(reg::CCSR), CALBYP | OFFSUC);
    b.set(reg::CR, ADSTART);
    assert_eq!(b.read(reg::CCSR), OFFSUC);
    assert_eq!(b.result(), code(1.0));
}

// ---- what the chip lacks ----

/// RM section 13.4.4: ADC_CFGR1 has no DMAEN and DMACFG, and EXTSEL only TIM1's
/// TRGO and channel 4. RM section 13.4.10: bit 15 of ADC_CCSR is reserved.
#[test]
fn what_the_adc_lacks_is_a_fault() {
    let cases = [
        (reg::CFGR1, DMAEN, "this chip lacks"),
        (reg::CFGR1, DMACFG, "this chip lacks"),
        (reg::CFGR1, EXTEN_RISING | EXTSEL_TIM3_TRGO, "a reserved hardware trigger"),
        (reg::CCSR, 1 << 15, "a reserved bit"),
        (reg::CR, 1 << 3, "a reserved bit"),
    ];
    for (offset, value, why) in cases {
        let text = chip().refused(offset, value);
        assert!(text.contains(why), "{offset:#x}, {value:#x}: {text}");
    }
}

// ---- the factory's words ----

/// RM table 4-5: 0x1FFF_0020 has VREFINT and 0x1FFF_002C, 0x1FFF_0030 and
/// 0x1FFF_0034 VREFBUF at 1.5 V, 2.048 V and 2.5 V, in the upper 16 bits. RM
/// section 13.4.3: "0x1501, indicating that the accurate value of VREFBUF is
/// 1.501 V".
#[test]
fn the_factory_words_have_the_references_in_bcd() {
    let mut b = chip();
    for (address, value) in F002B_C_FACTORY {
        assert_eq!(b.mcu.read(address, Size::Word), Ok(value), "{address:#x}");
    }
    let mut config = Config::new(py32f002b_c::device());
    for (symbol, volts) in
        [("VREFINT", "1.17 V"), ("VREF15", "1.501 V"), ("VREF20", "2 V"), ("VREF25", "2.543 V")]
    {
        config = config.param(symbol, volts).unwrap();
    }
    let mut b = chip_with(config);
    let words = [(0x22, 0x1170), (0x2E, 0x1501), (0x32, 0x2000), (0x36, 0x2543)];
    for (offset, value) in words {
        assert_eq!(b.mcu.read(0x1FFF_0000 + offset, Size::Half), Ok(value), "{offset:#x}");
    }
}

/// RM section 13.3.22: TS_CAL1 at 0x1FFF_0114 is at 30 °C, and TS_CAL2 at
/// 0x1FFF_0118 at 85 °C on the x6 version and at 105 °C on the x7 version. DS
/// chapter 7 has the PY32F002BW15S7-C as x7.
#[test]
fn the_factory_words_have_the_temperature_sensor_at_two_temperatures() {
    let typical = [("V30", 760_000), ("Avg_Slope", 2_500), ("VREFINT", 1_200_000)];
    let vrefbuf = [("VREF15", 1_500_000), ("VREF20", 2_048_000), ("VREF25", 2_500_000)];
    let voltages = typical.into_iter().chain(vrefbuf);
    let voltages: Voltages =
        voltages.map(|(symbol, uv)| (symbol.to_owned(), Voltage::from_uv(uv))).collect();
    for (part, high) in [("PY32F002BF15P6-C", 85.0), ("PY32F002BW15S7-C", 105.0)] {
        let words = calibration_f002b_c(&py32f002b_c::part(part).unwrap(), &voltages);
        let expected = [30.0, high].map(|celsius: f64| code(0.76 + 0.0025 * (celsius - 30.0)));
        assert!(words.contains(&(0x1FFF_0114, expected[0])), "{part}");
        assert!(words.contains(&(0x1FFF_0118, expected[1])), "{part}");
    }
}
