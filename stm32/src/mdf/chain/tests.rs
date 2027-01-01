use std::f64::consts::PI;

use super::*;

/// What a filter gives for a constant input of 1, once it has settled.
fn settled(order: usize, decimation: u32) -> i32 {
    let mut cic = Cic::new(order, decimation);
    let outputs = (0..decimation * 8).filter_map(|_| cic.push(1));
    outputs.last().unwrap()
}

/// RM0456 rev 7 section 40.7.5: "The CIC gain GCIC is given by" the decimation
/// to the power of the order.
#[test]
fn a_cic_has_a_gain_of_its_decimation_to_its_order() {
    for (order, decimation) in [(1, 512), (2, 100), (3, 48), (4, 48), (4, 7), (5, 16), (5, 31)] {
        assert_eq!(settled(order, decimation), (decimation as i32).pow(order as u32));
    }
}

/// RM0456 rev 7 section 40.4.7: the samples of a Sinc4 are the input's
/// convolution with four boxes that are as long as the decimation.
#[test]
fn a_cic_is_a_moving_average_to_its_order() {
    let input: Vec<i64> =
        (0..200u32).map(|n| i64::from(n.wrapping_mul(0x9E37_79B9) >> 31)).collect();
    let input: Vec<i64> = input.iter().map(|bit| 2 * bit - 1).collect();
    let mut expected = input.clone();
    for _ in 0..4 {
        expected =
            (0..expected.len()).map(|n| expected[n.saturating_sub(9)..=n].iter().sum()).collect();
    }
    let mut cic = Cic::new(4, 10);
    let outputs: Vec<_> = input.iter().filter_map(|&bit| cic.push(bit as i32)).collect();
    let expected: Vec<_> = expected.iter().skip(9).step_by(10).map(|&value| value as i32).collect();
    assert_eq!(outputs, expected);
}

/// RM0456 rev 7 section 40.7.5: "DSCIC must not exceed 26 bits."
#[test]
fn a_cic_wraps_around_at_26_bits() {
    // 90 to the power of 4 is 65,610,000, and 2 to the power of 26 67,108,864.
    assert_eq!(settled(4, 90), 65_610_000 - 67_108_864);
    assert_eq!(settled(4, 76), 33_362_176);
    // 32 to the power of 5 is 2 to the power of 25, which has no room for a
    // sign.
    assert_eq!(settled(5, 32), -(1 << 25));
}

/// RM0456 rev 7 table 395.
#[test]
fn scale_has_the_gains_of_the_table() {
    let gains = [
        (0x20, -48.2),
        (0x21, -44.6),
        (0x22, -42.1),
        (0x23, -38.6),
        (0x24, -36.1),
        (0x25, -32.6),
        (0x26, -30.1),
        (0x27, -26.6),
        (0x28, -24.1),
        (0x29, -20.6),
        (0x2A, -18.1),
        (0x2B, -14.5),
        (0x2C, -12.0),
        (0x2D, -8.5),
        (0x2E, -6.0),
        (0x2F, -2.5),
        (0x00, 0.0),
        (0x01, 3.5),
        (0x02, 6.0),
        (0x03, 9.5),
        (0x04, 12.0),
        (0x05, 15.6),
        (0x06, 18.1),
        (0x07, 21.6),
        (0x08, 24.1),
        (0x09, 27.6),
        (0x0A, 30.1),
        (0x0B, 33.6),
        (0x0C, 36.1),
        (0x0D, 39.6),
        (0x0E, 42.1),
        (0x0F, 45.7),
        (0x10, 48.2),
        (0x11, 51.7),
        (0x12, 54.2),
        (0x13, 57.7),
        (0x14, 60.2),
        (0x15, 63.7),
        (0x16, 66.2),
        (0x17, 69.7),
        (0x18, 72.2),
    ];
    for (code, gain) in gains {
        let input = if gain < 0.0 { 1 << 20 } else { 1 << 10 };
        let (output, saturates) = scale(input, code);
        assert!(!saturates || gain > 77.0);
        let measured = 20.0 * (f64::from(output) / f64::from(input)).log10();
        assert!((measured - gain).abs() < 0.07, "{code:#x} {measured}");
    }
    for code in 0..0x40 {
        assert_eq!(is_scale(code), gains.iter().any(|gain| gain.0 == code), "{code:#x}");
    }
}

/// RM0456 rev 7 section 40.4.7: "The signal is saturated at 24 bits."
#[test]
fn scale_saturates_at_24_bits() {
    assert_eq!(scale(MAX, 0), (MAX, false));
    assert_eq!(scale(MAX + 1, 0), (MAX, true));
    assert_eq!(scale(MIN, 0), (MIN, false));
    assert_eq!(scale(MIN - 1, 0), (MIN, true));
    assert_eq!(scale(-(1 << 25), 0x18), (MIN, true));
    assert_eq!(scale(3, 0x2E), (1, false));
    assert_eq!(scale(-3, 0x2E), (-2, false));
}

/// The gain, in decibels, of a filter at a frequency that is a part of its
/// sample rate. It is that of a sine and its quadrature.
fn gain(at: f64, mut filters: [impl FnMut(i32) -> i32; 2]) -> f64 {
    let (amplitude, settle, count) = (1_500_000.0, 6_000, 4_000);
    let mut sum = 0.0;
    for n in 0..settle + count {
        let angle = 2.0 * PI * at * f64::from(n);
        let value = [angle.cos(), angle.sin()].map(|value| (amplitude * value).round() as i32);
        let outputs = [filters[0](value[0]), filters[1](value[1])].map(f64::from);
        if n >= settle {
            sum += outputs[0].powi(2) + outputs[1].powi(2);
        }
    }
    10.0 * (sum / f64::from(count) / amplitude.powi(2)).log10()
}

fn reshape_gain(at: f64) -> f64 {
    let mut filters = [Reshape::default(), Reshape::default()];
    let [first, second] = &mut filters;
    let of = |filter: &'_ mut Reshape, sample| filter.push(sample).0;
    let mut first = |sample| of(first, sample);
    let mut second = |sample| of(second, sample);
    let filters: [&mut dyn FnMut(i32) -> i32; 2] = [&mut first, &mut second];
    gain(at, filters)
}

/// The curve of RM0456 rev 7 figure 370, whose frequencies are parts of half of
/// the sample rate: the lower plot, of the passband, as read from it.
#[test]
fn the_reshape_filter_has_the_response_of_the_figure() {
    for (at, expected) in [(0.0, 9.37), (0.113, 9.69), (0.188, 9.84), (0.213, 10.34)] {
        let gain = reshape_gain(at / 2.0);
        assert!((gain - expected).abs() < 0.03, "{at} {gain}");
    }
}

/// RM0456 rev 7 section 40.7.4 and figure 388: with a Sinc5 that decimates by
/// 16 before it, "the resulting in-band ripple is +-0.41 dB", and "the - 3 dB
/// cut-off frequency is 7061 Hz" where the filter runs at 64 kHz. Nothing of
/// this went into the fit.
#[test]
fn the_passband_has_the_ripple_and_the_end_of_the_manual() {
    let total = |at: f64| {
        let sinc = (PI * at).sin() / (16.0 * (PI * at / 16.0).sin());
        reshape_gain(at) + 100.0 * sinc.log10()
    };
    let gains: Vec<_> = (1..=108).map(|step| total(f64::from(step) / 1_000.0)).collect();
    let most = gains.iter().copied().fold(f64::MIN, f64::max);
    let least = gains.iter().copied().fold(f64::MAX, f64::min);
    assert!((0.7..0.84).contains(&(most - least)), "{least} {most}");
    let edge = total(7_061.0 / 64_000.0) - (most + least) / 2.0;
    assert!((-3.5..-2.5).contains(&edge), "{edge}");
    for at in [0.15, 0.2, 0.3, 0.4, 0.49] {
        assert!(reshape_gain(at) < -50.0, "{at} {}", reshape_gain(at));
    }
}

/// RM0456 rev 7 section 40.4.7 and its table 398: a filter of the first order
/// with a gain of 0 dB, which has lost 3 dB at the cut-off frequency.
#[test]
fn the_high_pass_filter_has_the_cut_off_frequencies_of_the_table() {
    for (cut_off, at) in (0..).zip([0.000_625, 0.001_25, 0.0025, 0.0095]) {
        let of = |at: f64| {
            let (mut first, mut second) = (HighPass::default(), HighPass::default());
            let mut first = |sample| first.push(sample, cut_off).0;
            let mut second = |sample| second.push(sample, cut_off).0;
            let filters: [&mut dyn FnMut(i32) -> i32; 2] = [&mut first, &mut second];
            gain(at, filters)
        };
        assert!((of(at) + 3.01).abs() < 0.05, "{cut_off} {}", of(at));
        assert!((of(0.4)).abs() < 0.01, "{}", of(0.4));
        // 20 dB less for a tenth of the frequency.
        assert!((of(at / 10.0) + 20.04).abs() < 0.6, "{}", of(at / 10.0));
    }
}

/// "The HPF output is saturated at 24 bits", and so is the reshape filter.
#[test]
fn the_filters_saturate() {
    let mut high_pass = HighPass::default();
    for _ in 0..2_000 {
        high_pass.push(MIN, 3);
    }
    assert_eq!(high_pass.push(MAX, 3), (MAX, true));
    let mut reshape = Reshape::default();
    let outputs: Vec<_> = (0..200).map(|_| reshape.push(MAX)).collect();
    assert_eq!(outputs[199], (MAX, true));
}
