//! Tests of the channels inside the chip: RM0456 rev 7 table 329 and sections
//! 34.4.27 and 34.4.28.

use super::*;

const PWR_VOSR: u32 = 0x4602_080C;
const DAC1: u32 = 0x4602_1800;

/// The bench at `celsius`, with 79.5 cycles of sampling, 19.9 µs, for
/// `channel`.
fn sampling(channel: usize, ccr: u32, celsius: f64) -> Bench {
    let mut b = bench_of(of(config().temperature(celsius)));
    b.set(reg::CCR, ccr).set(reg::SMPR, 6).set(reg::CHSELR, 1 << channel);
    b.calibrated().command(ADEN).us(40).set(reg::ISR, FLAGS);
    b
}

fn code_of(volts: f64) -> u32 {
    (volts / VDDA * 4096.0).round() as u32
}

/// DS14216 table 37: 1.215 V.
#[test]
fn channel_0_is_vrefint() {
    assert_eq!(sampling(VREFINT, VREFEN, 30.0).converted(1), [code_of(1.215)]);
}

/// DS14216 table 111: 752 mV at 30 °C, and 2.5 mV more for each degree.
#[test]
fn channel_13_is_the_temperature_sensor() {
    for (celsius, volts) in [(30.0, 0.752), (-40.0, 0.577), (130.0, 1.002)] {
        let mut b = sampling(VSENSE, VSENSESEL, celsius);
        assert_eq!(b.converted(1), [code_of(volts)], "{celsius}");
    }
    let mut b = sampling(VSENSE, VSENSESEL, 131.0);
    let what = "the ADCs' temperature sensor outside -40 to 130 degrees C";
    assert_eq!(b.command(ADSTART).fault(Time::from_us(30)), what);
    let mut b = ready();
    b.set(reg::CCR, VSENSESEL).set(reg::SMPR, 6).set(reg::CHSELR, 1 << 13).us(11);
    let what = "the ADCs' temperature sensor without a temperature for it to measure \
                (Config::temperature, or the Die of a part built by name)";
    assert_eq!(b.command(ADSTART).fault(Time::from_us(30)), what);
}

/// Section 34.4.28: "the converted digital value is VBAT/4".
#[test]
fn channel_14_is_a_quarter_of_vbat() {
    assert_eq!(sampling(VBAT, VBATEN, 30.0).converted(1), [0x400]);
}

/// Section 34.4.2, "VCORE (internal logic supply voltage)", and DS14216 section
/// 3.9.2: 0.9 V in range 4 and 1.0 V in range 3.
#[test]
fn channel_12_is_vcore() {
    for (vos, volts) in [(0b00, 0.9), (0b01, 1.0)] {
        let mut b = sampling(VCORE, 0, 30.0);
        b.put(PWR_VOSR, vos << 16).us(80);
        assert_eq!(b.converted(1), [code_of(volts)]);
    }
}

/// Section 34.7.17: CHN21SEL selects dac1_out1 or dac1_out2.
#[test]
fn channel_21_is_an_output_of_the_dac() {
    for (select, code) in [(0, 0x400), (1, 0xC00)] {
        let mut b = sampling(DAC, 0, 30.0);
        // DAC1EN, and both channels to the peripherals without the buffer.
        b.or(AHB3ENR, 1 << 6).us(1).put(DAC1 + 0x3C, 0b011 | 0b011 << 16);
        b.put(DAC1 + 0x20, 0x0C00_0400).put(DAC1, 1 | 1 << 16).us(12);
        assert_eq!(b.set(reg::OR, select).converted(1), [code]);
    }
}

/// Section 34.4.27: "The VSENSESEL bit must be set to enable the conversion of
/// VSENSE while VREFEN bit must be set to enable the conversion of VREFINT."
/// Section 34.4.28 has VBATEN.
#[test]
fn a_channel_inside_has_to_be_switched_on() {
    for (channel, ccr, what) in [
        (0, VSENSESEL | VBATEN, "a conversion of VREFINT with VREFEN in the ADC's CCR clear"),
        (13, VREFEN | VBATEN, "a conversion of VSENSE with VSENSESEL in the ADC's CCR clear"),
        (14, VREFEN | VSENSESEL, "a conversion of VBAT with VBATEN in the ADC's CCR clear"),
    ] {
        let mut b = sampling(channel, ccr, 30.0);
        assert_eq!(b.refused(reg::CR, ADVREGEN | ADSTART), what);
    }
}

/// The least sampling times: 12.65 µs for VREFINT (DS14216 table 37), 13 µs for
/// the sensor (table 111), 1 µs for VCORE (table 112) and 5 µs for VBAT (table
/// 113). 39.5 cycles are 9.9 µs, 7.5 are 1.9 µs and 3.5 are 0.9 µs.
#[test]
fn a_short_sample_of_a_channel_inside_is_a_finding() {
    for (channel, ccr, smp, findings) in [
        (VREFINT, VREFEN, 6, 0),
        (VREFINT, VREFEN, 5, 1),
        (VSENSE, VSENSESEL, 6, 0),
        (VSENSE, VSENSESEL, 5, 1),
        (VCORE, 0, 2, 0),
        (VCORE, 0, 1, 1),
        (VBAT, VBATEN, 5, 0),
        (VBAT, VBATEN, 4, 1),
    ] {
        let mut b = sampling(channel, ccr, 30.0);
        b.allow(FindingKind::SetupTime).set(reg::SMPR, smp).converted(1);
        assert_eq!(b.kinds(), vec![FindingKind::SetupTime; findings], "{channel}, {smp}");
    }
}

/// The longest start-up times: 6 µs of VREFINT's buffer (DS14216 table 37) and
/// 10 µs of the sensor's (table 111). The sampling takes 3.5 µs more, and the
/// latency 1 µs.
#[test]
fn a_channel_inside_takes_time_to_start() {
    for (channel, bit, wait, findings) in [
        (VREFINT, VREFEN, 1, 1),
        (VREFINT, VREFEN, 6, 0),
        (VSENSE, VSENSESEL, 5, 1),
        (VSENSE, VSENSESEL, 10, 0),
    ] {
        let mut b = sampling(channel, 0, 30.0);
        // Too short a sampling time is a finding as well.
        b.allow(FindingKind::SetupTime).set(reg::SMPR, 0).set(reg::CCR, bit).us(wait);
        b.converted(1);
        assert_eq!(b.kinds().len(), 1 + findings, "{channel}, {wait}");
    }
}
