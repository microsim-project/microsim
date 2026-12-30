//! Tests of the PY32F040-E's ADC against its Reference Manual V0.2 ("RM") and
//! its Datasheet V1.2 ("DS"), for what differs from the PY32F040's.

use microsim_core::param::Param;

use super::tests::*;
use super::*;
use crate::py32f040_e::{Config, device};
use crate::testing::{Bench, RCC_APBENR1};

fn bench() -> Bench {
    bench_with(Config::new(device()))
}

/// The bench with 1 V on PA1, which is the sequence.
fn with_input() -> Bench {
    let mut b = bench();
    let (net, gnd) = (b.mcu.pad("PA1").unwrap(), b.mcu.rails.gnd);
    b.mcu.sim.source_add(net, gnd, 1.0);
    b.list(&[1]);
    b
}

/// RM section 15.3.5: channel 23 is the temperature sensor, 17 VREFINT and 18
/// VCC/3. DS table 5-30: V30 is 0.76 V and Avg_Slope 2.5 mV/°C, typically. The
/// table of RM section 15.11.6 has the field of channel 23 in ADC_SMPR1.
#[test]
fn the_temperature_sensor_is_channel_23() {
    for (channel, volts) in [(23, 0.8975), (17, 1.2), (18, 1.1)] {
        let mut b = bench_with(Config::new(device()).temperature(85.0));
        b.or(RCC_CR, 1 << 21).list(&[channel]);
        b.set(reg::SMPR[0], 7 << 9).set(reg::SMPR[1], 0o77 << 21);
        b.power_up(TSVREFE).pass(1000).set(reg::CR2, START | TSVREFE);
        assert_eq!(b.data(), scaled(volts, VCC), "channel {channel}");
        assert_eq!(b.found(), []);
    }
}

/// RM section 15.3.5 has no channel 16.
#[test]
fn channel_16_is_reserved() {
    let mut b = bench_with(Config::new(device()).temperature(30.0));
    b.list(&[16]).power_up(TSVREFE);
    assert!(b.refused(reg::CR2, START | TSVREFE).contains("reserved channel"));
}

/// RM section 15.11.3, VREFBUFF_SEL: 00 is 1.5 V, 01 2.048 V and 10 2.5 V, as
/// in DS table 5-33.
#[test]
fn vrefbuf_has_three_voltages() {
    for (select, full) in [(0b00, 1.5), (0b01, 2.048), (0b10, 2.5)] {
        let mut b = with_input();
        b.convert(VREFBUF_EN | select << 26);
        assert_eq!(b.data(), scaled(1.0, full), "VREFBUFF_SEL {select}");
        assert_eq!(b.found(), []);
    }
    let text = bench().refused(reg::CR2, VREFBUF_EN | 0b11 << 26);
    assert!(text.contains("reserved"), "{text}");
}

/// RM section 15.3.3: tSTAB is "not less than 1 μs", which is 8 cycles.
#[test]
fn the_adc_is_stable_after_1_us() {
    for (cycles, found) in [(8, vec![]), (7, vec![FindingKind::Busy])] {
        let mut b = with_input();
        b.mcu.sim.allow(FindingKind::Busy);
        let on = b.set(reg::CR2, ON).cycle();
        b.pass(cycles).set(reg::CR2, START);
        assert_eq!(b.until_flag(EOC) - on, 8 + CONVERSION);
        assert_eq!(b.found(), found);
    }
}

/// DS table 5-25: VCCA is 1.8 V at least.
#[test]
fn the_adc_works_from_1_8_v() {
    for (volts, fine) in [(1.75, false), (1.85, true)] {
        let mut b = with_input();
        b.mcu.volts_set(volts);
        b.power_up(0);
        if fine {
            b.set(reg::CR2, START);
            assert_eq!(b.data(), scaled(1.0, volts));
        } else {
            assert!(b.refused(reg::CR2, START).contains("VCC below 1.8 V"));
        }
    }
}

/// RM section 4.4.2: TS_CAL1 is for 30 °C and TS_CAL2 for 105 °C. V30 is 0.76
/// V, and the slope 2.5 mV/°C.
#[test]
fn ts_cal2_is_at_105_degrees() {
    let config = Config::new(device()).param("V30", Param::Maximum).unwrap();
    let mut b = bench_with(config);
    let mut word = |address| b.mcu.read(address, Size::Word).unwrap();
    assert_eq!(word(0x1FFF_3228), scaled(0.785, 3.3));
    assert_eq!(word(0x1FFF_3230), scaled(0.785 + 75.0 * 0.0025, 3.3));
}

/// RM section 15.3.8: "after enabling EXTTRIG", an event starts a conversion.
/// Nothing has setting ADON again do so.
#[test]
fn a_write_that_changes_nothing_starts_nothing() {
    let mut b = with_input();
    b.power_up(0).set(reg::CR2, ON).pass(200);
    assert_eq!(b.read(reg::SR), 0);
}

/// AN1034E is about the PY32F040 alone, so a start with EOC set and a
/// calibration at 8 MHz with ADC_DIV at 2 are no findings here. No hardware
/// test has settled it.
#[test]
fn what_an1034e_warns_of_is_no_finding() {
    let mut b = with_input();
    b.set(reg::CR2, CAL).pass(500).convert(0);
    b.until_flag(EOC);
    b.set(reg::CR2, START).pass(100);
    assert_eq!(b.found(), []);
}

#[test]
fn injected_conversions_are_refused() {
    let text = bench().refused(reg::CR2, JEXTTRIG);
    assert!(text.contains("injected") && !text.contains("AN1034E"), "{text}");
}

/// PY32F07X-E Reference Manual V0.2 section 16.3.5: OPA3_VIN is channel 16. An
/// amplifier with its inputs at fixed voltages is at 0.1 V or VCC - 0.2 V
/// (PY32F072-E Datasheet V1.2 table 5-30).
fn on_opa3(smp0: u32) -> Bench {
    let mut b = bench_with(Config::new(crate::py32f072_e::device()));
    for (pin, volts) in [("PB13", 1.1), ("PB12", 1.0)] {
        let (net, gnd) = (b.mcu.pad(pin).unwrap(), b.mcu.rails.gnd);
        b.mcu.sim.source_add(net, gnd, volts);
    }
    b.or(RCC_APBENR1, 1 << 30);
    b.mcu.write(0x4001_0334, Size::Word, 1 << 7).unwrap(); // OPA_CR1: EN3
    b.or(RCC_CR, 1 << 21).list(&[16]);
    b.set(reg::SMPR[1], 7 << 18).set(reg::SMPR[2], smp0);
    b.power_up(0).pass(400);
    b
}

#[test]
fn the_third_amplifier_is_channel_16_of_the_py32f07x_e() {
    let mut b = on_opa3(7);
    b.set(reg::CR2, START);
    assert_eq!(b.data(), scaled(VCC - 0.2, VCC));
    assert_eq!(b.found(), []);
}

/// PY32F07X-E Reference Manual V0.2 section 16.3.5: "Use channel 16 to ensure
/// that SMP16 and SMP0 are set to the same value".
#[test]
fn channel_16_of_the_py32f07x_e_needs_the_sampling_time_of_channel_0() {
    let mut b = on_opa3(6);
    b.mcu.sim.allow(FindingKind::Erratum);
    b.set(reg::CR2, START);
    assert_eq!(b.data(), scaled(VCC - 0.2, VCC));
    assert_eq!(b.found(), [FindingKind::Erratum]);
}

/// PY32F07X-E Reference Manual V0.2 section 16.3.5: ADC_IN23 is the temperature
/// sensor, which needs nothing of channel 0.
#[test]
fn the_temperature_sensor_of_the_py32f07x_e_is_channel_23() {
    let mut b = bench_with(Config::new(crate::py32f071_e::device()).temperature(85.0));
    b.or(RCC_CR, 1 << 21).list(&[23]).set(reg::SMPR[0], 7 << 9);
    b.power_up(TSVREFE).pass(1000).set(reg::CR2, START | TSVREFE);
    assert_eq!(b.data(), scaled(0.8975, VCC));
    assert_eq!(b.found(), []);
}
