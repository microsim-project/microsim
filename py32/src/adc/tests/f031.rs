//! Tests of the PY32F031's ADC against its Reference Manual V0.6 ("RM") and its
//! Datasheet V1.1 ("DS").
//!
//! The chip is on 3.3 V. PCLK runs at 8 MHz and so does the ADC's clock, unless
//! a test divides it.

use super::*;
use crate::py32f031;

const OPA_CR: u32 = 0x4001_0334;
const SMPR0: u32 = reg::F031_SMPR[0];
const SMPR1: u32 = reg::F031_SMPR[1];
const SEQR0: u32 = reg::F031_SEQR[0];
const SEQR1: u32 = reg::F031_SEQR[1];
const CHSELR: u32 = reg::F031_CHSELR;
/// HCLK's cycles in a microsecond.
const US: u64 = 8;

fn chip_with(config: Config) -> Bench {
    let mut b = Bench::with(config, ADC).enable(RCC_APBENR2, 1 << 20);
    b.or(RCC_APBENR1, 1 << 30);
    b.mcu.volts_set(VCC);
    b.at(100);
    b
}

fn chip() -> Bench {
    chip_with(Config::new(py32f031::device()).temperature(70.0))
}

/// The bench with a pin at `volts`.
fn put(b: &mut Bench, pin: &str, volts: f64) {
    let (net, gnd) = (b.mcu.pad(pin).unwrap(), b.mcu.rails.gnd);
    b.mcu.sim.source_add(net, gnd, volts);
}

/// PA1 to PA3, channels 1 to 3, at 0.5 V for each number.
fn with_inputs() -> Bench {
    let mut b = chip();
    for (pin, volts) in [("PA1", 0.5), ("PA2", 1.0), ("PA3", 1.5)] {
        put(&mut b, pin, volts);
    }
    b
}

/// The bench with PA1 at `volts`, as the only channel.
fn with_channel_1(volts: f64) -> Bench {
    let mut b = chip();
    put(&mut b, "PA1", volts);
    b.set(CHSELR, 1).set(SEQR0, 1);
    b
}

// ---- the sequence ----

/// DS table 3-2 and RM section 14.3.6: ADC_IN0 to ADC_IN9 are PA0 to PA7, PB0
/// and PB1. RM sections 14.11.10 and 14.11.11: SQ0 to SQ7 are in ADC_SEQR0 and
/// SQ8 to SQ14 in ADC_SEQR1.
#[test]
fn the_sequence_has_the_channel_of_each_place() {
    let pins = ["PA0", "PA1", "PA2", "PA3", "PA4", "PA5", "PA6", "PA7", "PB0", "PB1"];
    let mut b = chip();
    let volts = |channel: u32| 0.3 * f64::from(channel + 1);
    for (channel, pin) in (0..).zip(pins) {
        put(&mut b, pin, volts(channel));
    }
    // Channel 9 first and channel 0 last.
    b.set(CHSELR, 0x3FF).set(SEQR0, 0x2345_6789).set(SEQR1, 0x01).set(reg::CFGR1, WAIT);
    b.start();
    for channel in (0..10).rev() {
        b.until(EOC);
        assert_eq!(b.wait(1).read(reg::DR), code(volts(channel)), "channel {channel}");
    }
    assert_ne!(b.read(reg::ISR) & EOSEQ, 0);
}

/// RM section 14.3.6: "The ADC_CHSELR register controls the transition
/// priority", so its bits are places, with SCANDIR "from SQ14 to SQ0" (section
/// 14.11.4).
#[test]
fn chselr_selects_places_and_scandir_goes_over_them_downwards() {
    for (scandir, expected) in [(0, [3, 2, 3]), (SCANDIR, [3, 2, 3])] {
        let mut b = with_inputs();
        // SQ1, SQ3 and SQ14 of a sequence whose other places are channel 1.
        b.set(SEQR0, 0x1111_2131).set(SEQR1, 0x311_1111);
        b.set(CHSELR, 1 << 14 | 1 << 3 | 1 << 1).set(reg::CFGR1, WAIT | scandir).start();
        for channel in expected {
            b.until(EOC);
            assert_eq!(b.wait(1).read(reg::DR), code(0.5 * f64::from(channel)));
        }
    }
    let mut b = with_inputs();
    b.set(SEQR0, 0x321).set(CHSELR, 0b111).set(reg::CFGR1, WAIT | SCANDIR).start();
    for channel in [3, 2, 1] {
        b.until(EOC);
        assert_eq!(b.wait(1).read(reg::DR), code(0.5 * f64::from(channel)));
    }
}

/// RM section 14.3.5: "ADC_CHSELR is written with ADEN = 0 and ADSTART = 0".
/// AN1038 V1.6 section 7.1: channels configured after enabling fail.
#[test]
fn the_sequence_is_locked_with_aden_set() {
    let mut b = with_channel_1(1.0);
    b.set(reg::CR, ADEN);
    for (offset, value) in [(CHSELR, 2), (SEQR0, 2), (SEQR1, 2)] {
        assert!(b.refused(offset, value).contains("channels with ADEN set"));
    }
    assert!(chip().refused(SEQR0, 0xF0).contains("reserved channel 15"));
}

// ---- timing ----

/// RM sections 14.11.6 and 14.11.7: SMPx is the sampling time of channel x, 3.5
/// to 239.5 cycles. RM section 14.3.7: a conversion of 12 bits takes 12.5 more.
/// The table of section 14.3.6 has SMPx by the place in the sequence instead.
#[test]
fn each_channel_has_a_sampling_time() {
    let cycles = [16, 18, 20, 26, 41, 54, 147, 252];
    for (smp, expected) in (0..).zip(cycles) {
        let mut b = with_inputs();
        // Channel 2 first, with a time of its own.
        b.set(SEQR0, 0x12).set(CHSELR, 0b11).set(SMPR0, smp << 3 | 1 << 6 | 7);
        let start = b.start();
        let first = b.until(EOC);
        assert_eq!(first, start + 18);
        b.set(reg::ISR, EOC);
        assert_eq!(b.until(EOC), first + expected, "SMP {smp}");
    }
}

/// DS table 5-26, fADC: 0.8 to 16 MHz, and 8 MHz at most with VCC below 2.3 V.
#[test]
fn the_clock_has_its_limits_by_the_supply() {
    let cases = [(0, 3.3, true), (0, 2.2, true), (3, 3.3, true), (4, 3.3, false)];
    for (ckmode, vcc, fine) in cases {
        let mut b = with_channel_1(1.0);
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        b.mcu.volts_set(vcc);
        b.set(reg::CFGR2, ckmode << 28).start();
        let expected = if fine { &[][..] } else { &[FindingKind::ClockFrequency] };
        assert_eq!(b.kinds(), expected, "CKMODE {ckmode}, {vcc} V");
    }
}

/// RM section 14.11.5: on the HSI "the ADC_CLK frequency cannot be higher than
/// the PCLK division of 2".
#[test]
fn on_the_hsi_the_clock_is_at_most_half_of_pclk() {
    for (ckmode, fine) in [(0b1000, false), (0b1001, true)] {
        let mut b = with_channel_1(1.0);
        b.mcu.sim.allow(FindingKind::ClockFrequency);
        b.set(reg::CFGR2, ckmode << 28).start();
        assert_eq!(b.kinds().is_empty(), fine, "CKMODE {ckmode:#b}");
        assert_eq!(b.result(), code(1.0));
    }
}

/// RM section 14.7.1, note 2: "After polling EOC = 1 in WAIT mode, you need to
/// wait for 1 ADC_CLK clock before reading DR."
#[test]
fn a_read_at_once_after_eoc_with_wait_is_a_finding() {
    for (mode, cycles, fine) in [(WAIT, 0, false), (WAIT, 1, false), (WAIT, 2, true), (0, 0, true)]
    {
        let mut b = with_channel_1(1.0);
        b.mcu.sim.allow(FindingKind::Busy);
        // PCLK / 2.
        b.set(reg::CFGR2, 1 << 28).set(reg::CFGR1, mode).start();
        b.until(EOC);
        b.wait(cycles).read(reg::DR);
        assert_eq!(b.kinds().is_empty(), fine, "{mode:#x}, {cycles} cycles");
    }
}

// ---- the channels inside the chip ----

/// RM section 14.3.6: TS_VIN is ADC_IN10, VREFINT ADC_IN11 and VCCA/3 ADC_IN12.
/// RM section 14.11.14: TSVREFINTEN enables the first two. DS table 5-32: 0.76
/// V at 30 °C and 2.5 mV for each degree. DS table 5-34: VREFINT is 1.2 V.
#[test]
fn channels_10_to_12_are_the_sensor_vrefint_and_a_third_of_vcc() {
    let mut b = chip();
    b.set(SEQR0, 0xCBA).set(CHSELR, 0b111).set(SMPR1, 0x1FF).set(reg::CFGR1, WAIT);
    b.set(reg::CCR, TSVREFINTEN).wait(120 * US).start();
    for volts in [0.86, 1.2, 1.1] {
        b.until(EOC);
        assert_eq!(b.wait(1).read(reg::DR), code(volts));
    }
    assert_eq!(b.kinds(), []);
    for (channel, what) in [(10, "temperature sensor, which"), (11, "VREFINT, which")] {
        let mut b = chip();
        b.set(SEQR0, channel).set(CHSELR, 1).set(SMPR1, 0x1FF).start();
        let later = b.mcu.now() + Time::from_us(50);
        let text = b.mcu.advance_to(later).unwrap_err().to_string();
        assert!(text.contains(what), "{text}");
    }
}

/// RM section 14.3.6: "the OPA1 output is connected to ADC_IN13, and the OPA2
/// output is connected to ADC_IN14". Without feedback the output ends 0.2 V
/// below VCC (DS table 5-31).
#[test]
fn channels_13_and_14_are_the_operational_amplifiers() {
    for (channel, enable, [plus, minus]) in
        [(13, 1 << 5, ["PA9", "PA10"]), (14, 1 << 6, ["PB3", "PA15"])]
    {
        let mut b = chip();
        put(&mut b, plus, 1.1);
        put(&mut b, minus, 1.0);
        b.mcu.write(OPA_CR, Size::Word, enable).unwrap();
        b.set(SEQR0, channel).set(CHSELR, 1).set(SMPR1, 0x7FFF).wait(200).start();
        assert_eq!(b.result(), code(3.1), "channel {channel}");
        assert_eq!(b.kinds(), []);
    }
}

/// DS table 5-26, tsamp_setup of the internal channels, and table 5-32 of the
/// sensor: at least 20 µs. 239.5 cycles at 8 MHz are 29.9 µs, and 134.5 are
/// 16.8 µs.
#[test]
fn an_internal_channel_sampled_for_less_than_20_us_is_a_finding() {
    for channel in 10..15 {
        for (smp, fine) in [(7, true), (6, false)] {
            let mut b = chip();
            b.mcu.sim.allow(FindingKind::SetupTime);
            for (pin, volts) in [("PA9", 1.1), ("PA10", 1.0), ("PB3", 1.1), ("PA15", 1.0)] {
                put(&mut b, pin, volts);
            }
            b.mcu.write(OPA_CR, Size::Word, 0b11 << 5).unwrap();
            b.set(SEQR0, channel).set(CHSELR, 1).set(SMPR1, smp << (3 * (channel - 10)));
            b.set(reg::CCR, TSVREFINTEN).wait(120 * US).start();
            b.result();
            assert_eq!(b.kinds().is_empty(), fine, "channel {channel}, SMP {smp}");
        }
    }
}

// ---- VREFBUF ----

/// RM section 14.11.3, VREFBUF_SEL, and DS table 5-35: 1.024 V, 1.5 V, 2.048 V
/// and 2.5 V.
#[test]
fn vrefbuf_is_the_full_scale_at_one_of_four_voltages() {
    for (select, full) in (0..).zip([1.024, 1.5, 2.048, 2.5]) {
        let mut b = with_channel_1(0.8);
        let on = VREFBUF_EN | select << 6;
        b.set(reg::CR, on).wait(15 * US).set(reg::CR, on | ADEN).wait(8);
        b.set(reg::CR, on | ADSTART);
        assert_eq!(b.result(), (0.8 / full * 4095.0_f64).round() as u32, "{full} V");
    }
}

// ---- the rest of the registers ----

/// RM section 14.11.4, AWDCH: "the CHSELR register configuration channel 1
/// corresponding to AWDCH needs to be configured to 0". Puya's HAL and LL
/// drivers write the channel less 1 too, although the same table names 0000
/// channel 0.
#[test]
fn awdch_is_the_channel_less_1() {
    for (awdch, flagged) in [(0, false), (1, true), (2, false)] {
        let mut b = with_inputs();
        // Channel 2 alone is above the window.
        b.set(SEQR0, 0x21).set(CHSELR, 0b11).set(reg::TR, code(0.8) << 16);
        b.set(reg::CFGR1, AWDEN | AWDSGL | awdch << 26 | OVRMOD).start();
        b.until(EOSEQ);
        assert_eq!(b.read(reg::ISR) & AWD != 0, flagged, "AWDCH {awdch}");
    }
    for awdch in [14, 15] {
        let text = chip().refused(reg::CFGR1, AWDEN | AWDSGL | awdch << 26);
        assert!(text.contains("a reserved channel in AWDCH"), "{text}");
    }
}

/// AN1038 V1.6 section 7.1: the ADC has to be off for a change from continuous
/// to single conversions.
#[test]
fn cont_cannot_be_cleared_with_aden_set() {
    let mut b = with_channel_1(1.0);
    b.set(reg::CFGR1, CONT).set(reg::CR, ADEN);
    assert!(b.refused(reg::CFGR1, 0).contains("clearing CONT with ADEN set"));
    b.set(reg::CR, ADDIS).set(reg::CFGR1, 0);
}

/// RM section 14.11.4, EXTSEL: 000 is TIM1_TRGO, 001 TIM1_CC4, 010 TIM2_TRGO
/// and 111 EXTI11.
#[test]
fn the_hardware_triggers_are_those_of_the_manual() {
    chip().set(reg::CFGR1, EXTEN_RISING | EXTSEL_TIM1_TRGO);
    chip().set(reg::CFGR1, EXTEN_RISING | EXTSEL_TIM2_TRGO);
    let cases = [
        (0b001, "TIM1_CC4"),
        (0b011, "a reserved hardware trigger"),
        (0b100, "a reserved hardware trigger"),
        (0b111, "EXTI's line 11"),
    ];
    for (extsel, what) in cases {
        let text = chip().refused(reg::CFGR1, EXTEN_RISING | extsel << 6);
        assert!(text.contains(what), "{text}");
    }
}

/// RM section 14.11.4, EXTSEL 000 and 010: the update events of TIM1 and TIM2,
/// which MMS 010 makes their TRGO, each start a conversion.
#[test]
fn the_timers_start_conversions_with_their_trgo() {
    let timers = [
        (RCC_APBENR2, 1 << 11, 0x4001_2C00, EXTSEL_TIM1_TRGO),
        (RCC_APBENR1, 1, 0x4000_0000, EXTSEL_TIM2_TRGO),
    ];
    for (clock, bit, base, extsel) in timers {
        let mut b = with_channel_1(1.0);
        b.or(clock, bit).or(base + 0x04, 0b010 << 4);
        b.mcu.write(base + 0x2C, Size::Word, 999).unwrap();
        b.set(reg::CFGR1, EXTEN_RISING | extsel).start();
        assert_eq!(b.wait(500).read(reg::ISR) & EOC, 0, "{base:#x}");
        let now = b.mcu.cycles();
        b.or(base, 1);
        for period in 1..=3 {
            let cycle = b.until(EOC);
            let expected = now + 1000 * period;
            assert!((expected..expected + 60).contains(&cycle), "{base:#x}: {cycle}");
            assert_eq!(b.read(reg::DR), code(1.0));
        }
    }
}

/// DS table 5-26: a calibration takes up to 119 cycles. RM section 14.11.13:
/// OFFSUC says that it succeeded, and CAPSUC with CALSEL set.
#[test]
fn a_calibration_sets_its_flags() {
    for (calsel, flags) in [(0, OFFSUC), (CALSEL, OFFSUC | CALSUC)] {
        let mut b = chip();
        b.set(reg::CCSR, calsel).set(reg::CR, ADCAL).wait(118);
        assert_eq!(b.read(reg::CR), ADCAL);
        b.wait(1);
        assert_eq!((b.read(reg::CR), b.read(reg::CCSR)), (0, calsel | flags));
    }
}

/// RM section 14.11.
#[test]
fn the_registers_have_only_the_bits_of_the_manual() {
    let cases = [
        (SMPR0, 1 << 30, "a reserved bit"),
        (SMPR1, 1 << 15, "a reserved bit"),
        (CHSELR, 1 << 15, "a reserved bit"),
        (SEQR1, 1 << 28, "a reserved bit"),
        (reg::CCR, 1 << 22, "a reserved bit"),
        (reg::CR, MSBSEL, "MSBSEL"),
        (reg::CCSR, CALSET, "CALSET"),
        (reg::FACTORS[0], 0, "it has no register"),
    ];
    for (offset, value, what) in cases {
        let text = chip().refused(offset, value);
        assert!(text.contains(what), "{offset:#x}: {text}");
    }
    let mut b = chip();
    for (offset, value) in [(SMPR0, 0x3FFF_FFFF), (SMPR1, 0x7FFF), (SEQR0, 0x7654_3210)] {
        assert_eq!(b.set(offset, value).read(offset), value);
    }
    assert_eq!(b.set(SEQR1, 0xEDC_BA98).read(SEQR1), 0xEDC_BA98);
    assert_eq!(b.set(CHSELR, 0x7FFF).read(CHSELR), 0x7FFF);
    assert!(
        b.set(reg::CR, ADEN).wait(8).set(reg::CR, ADSTART).refused(SMPR0, 0).contains("ADSTART")
    );
}
