//! Tests of the samples that the chain of filters gives.

use std::f64::consts::PI;

use super::*;

/// A sine of `hz` and of the amplitude `amplitude`, as bits at `rate`.
fn sine(hz: f64, amplitude: f64, rate: f64) -> impl Fn(u32) -> f64 {
    move |n| amplitude * (2.0 * PI * hz * f64::from(n) / rate).sin()
}

/// The amplitude of the samples, from their power without the mean.
fn amplitude(samples: &[i32]) -> f64 {
    let count = samples.len() as f64;
    let mean = samples.iter().map(|&sample| f64::from(sample)).sum::<f64>() / count;
    let power = samples.iter().map(|&sample| (f64::from(sample) - mean).powi(2)).sum::<f64>();
    (2.0 * power / count).sqrt()
}

/// RM0456 rev 7 section 40.4.7: the CIC filters with their gains, and SCALE,
/// which may change while the filter runs.
#[test]
fn a_sample_has_the_gains_of_the_cic_and_of_scale() {
    let sinc4 = 8 * 8 * 8 * 8;
    for (cicr, expected) in [
        (SINC5, FULL),
        (SINC4, sinc4),
        (SINC4 | 1 << 20, sinc4 * 3 / 2),
        (SINC4 | 0x2C << 20, sinc4 / 4),
        (15 << 8 | 5 << 4, 1 << 20),
        // A decimation by 2 at least.
        (4 << 4, 16),
    ] {
        let samples = listening(HALF, LF).filter(cicr, BARE, 6 << 20).samples(2);
        assert_eq!(samples, [expected; 2], "{cicr:#x}");
    }
    let mut b = listening(HALF, LF);
    b.filter(SINC4, BARE, 4 << 20).sample();
    b.set(reg::DFLTCICR, SINC4 | 2 << 20).pass(10);
    assert_eq!(b.samples(4)[3], 2 * sinc4);
}

/// "If the application attempts to write a new gain value while the previous
/// one is not yet applied, this new gain value is ignored" (RM0456 rev 7
/// section 40.4.7).
#[test]
fn a_gain_is_ignored_until_the_last_one_is_applied() {
    let mut b = bench();
    b.set(reg::CKGCR, 99 << 24 | CKGDEN).pass(100);
    b.filter(SINC5, BARE, 0).pass(100).set(reg::DFLTCICR, SINC5 | 1 << 20);
    assert_eq!(b.get(reg::DFLTCICR), SINC5);
    b.set(reg::DFLTCICR, SINC5 | 2 << 20).pass(100);
    assert_eq!(b.get(reg::DFLTCICR), SINC5 | 1 << 20);
    // One that is the same is not a change to wait for.
    b.set(reg::DFLTCICR, SINC5 | 1 << 20).set(reg::DFLTCICR, SINC5 | 3 << 20).pass(100);
    assert_eq!(b.get(reg::DFLTCICR), SINC5 | 3 << 20);
}

/// RM0456 rev 7 section 40.4.7: SATF tells of a sample beyond 24 bits.
#[test]
fn a_saturated_sample_sets_satf() {
    // 8 to the power of 5, times 256, is one more than 24 bits have.
    let mut b = listening(HALF, LF);
    b.filter(SINC5 | 0x10 << 20, BARE, 4 << 20);
    assert_eq!((b.sample(), b.flags() & filter::SATF), (chain::MAX, filter::SATF));
    let mut b = listening(HALF, LF);
    b.filter(SINC5 | 0x0F << 20, BARE, 4 << 20);
    assert_eq!((b.sample(), b.flags() & filter::SATF), (FULL * 192, 0));
}

/// The bits of RM0456 rev 7 table 406 for the microphone: a kernel clock of 4
/// MHz in place of 6.144 MHz, so that its 1.024 MHz are 1 MHz, and samples at
/// 15,625 Hz.
fn audio(hz: f64, level: f64, cr: u32) -> Vec<i32> {
    let bits = modulated(sine(hz, level, 1_000_000.0), 20_000);
    let mut b = bench();
    b.microphone("PB3", move |n| [bits[n as usize], false]);
    b.start(1 << 24 | HALF, LF);
    b.filter(1 << 20 | 15 << 8 | 5 << 4, 0x200, cr);
    let samples = b.samples(210);
    assert_eq!(b.flags() & (filter::SATF | filter::RFOVRF | filter::DOVRF), 0);
    samples[60..].to_vec()
}

/// The sine of a microphone has the amplitude of RM0456 rev 7 section 40.7.5:
/// "D1N x 10^(GdBSCALE/20) x 10^(9.5/20)". Its 9.5 dB are "typical", and the
/// filter of figure 370 has 8.7 to 9.5 dB with the Sinc5, as in figure 388.
#[test]
fn a_sine_has_the_amplitude_of_the_manual() {
    for hz in [625.0, 2_500.0, 5_000.0] {
        let measured = amplitude(&audio(hz, 0.5, 0));
        let expected = f64::from(1 << 20) * 1.5 * 10f64.powf(9.5 / 20.0) * 0.5;
        let gain = 20.0 * (measured / expected).log10();
        assert!((-0.9..0.05).contains(&gain), "{hz} {gain}");
    }
}

/// The reshape filter takes the image out that would fold into the samples.
#[test]
fn a_tone_above_half_the_sample_rate_is_gone() {
    let wanted = amplitude(&audio(2_500.0, 0.5, 0));
    let image = amplitude(&audio(13_125.0, 0.5, 0));
    assert!(20.0 * (image / wanted).log10() < -45.0, "{image} {wanted}");
}

/// RM0456 rev 7 section 40.8.7 RSFLTD: with it set, the reshape filter gives a
/// sample for each one that it takes, and otherwise for each four.
#[test]
fn the_reshape_filter_decimates_by_four() {
    let period = |rsfr| {
        let mut b = listening(HALF, LF);
        b.filter(31 << 8 | 5 << 4 | 0x27 << 20, rsfr, 0);
        b.samples(3);
        let from = b.mcu.now();
        b.samples(8);
        ((b.mcu.now() - from).as_ps() / 8_000_000) as u32
    };
    // 32 periods of 2 MHz.
    assert!(period(filter::HPFBYP | filter::RSFLTD).abs_diff(16) <= 1);
    assert!(period(filter::HPFBYP).abs_diff(64) <= 1);
}

/// RM0456 rev 7 section 40.4.7: the reshape filter "takes 24 clock cycles of
/// adf_proc_ck clock to process one sample", and sets RFOVRF if one comes
/// before.
#[test]
fn a_sample_too_early_for_the_reshape_filter_sets_rfovrf() {
    for (decimation, expected) in [(12, 0), (11, filter::RFOVRF)] {
        let mut b = listening(HALF, LF);
        b.filter((decimation - 1) << 8 | 5 << 4, filter::HPFBYP, 0).pass(40);
        assert_eq!(b.flags() & filter::RFOVRF, expected, "{decimation}");
    }
}

/// The high-pass filter takes the mean out of the samples.
#[test]
fn the_high_pass_filter_removes_a_constant() {
    let mut b = listening(HALF, LF);
    let samples = b.filter(SINC5, filter::RSFLTBYP | 3 << 8, 4 << 20).samples(400);
    assert!(samples[0] > FULL * 3 / 4, "{}", samples[0]);
    assert!(samples[399].abs() <= 1, "{}", samples[399]);
}
