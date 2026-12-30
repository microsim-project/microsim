//! Tests of the functions of the CORDIC against the same in double precision.

use std::f64::consts::PI;

use super::*;

/// The bound of RM0456 rev 7 table 209 for 4, 8, … 24 iterations, as powers of
/// two, in q1.31 and in q1.15.
const CIRCULAR_BOUNDS: [[i32; 2]; 6] =
    [[-3, -3], [-7, -7], [-11, -11], [-15, -15], [-18, -16], [-19, -16]];
const HYPERBOLIC_BOUNDS: [[i32; 2]; 6] =
    [[-2, -2], [-6, -6], [-10, -10], [-13, -13], [-17, -15], [-18, -15]];
/// The square root needs three.
const ROOT_BOUNDS: [[i32; 2]; 3] = [[-7, -7], [-14, -14], [-19, -15]];

const ONE_Q31: f64 = 2_147_483_648.0;

fn number(arg: i32) -> f64 {
    f64::from(arg) / ONE_Q31
}

/// `count` arguments from the first to the last of `function`'s range at
/// `scale`.
fn arguments(function: Function, scale: u32, count: i64) -> impl Iterator<Item = i32> {
    let (first, last) = function.range(scale).unwrap();
    let (first, last) = (i64::from(first), i64::from(last));
    (0..=count).map(move |step| (first + (last - first) * step / count) as i32)
}

/// Check `function` on `args` against `expected`, in both formats and at each
/// number of iterations that `bounds` has, times `looser`. Only RES1 counts
/// where a function has no RES2. `is_angle` is for each result.
#[track_caller]
fn check(
    function: Function,
    args: [i32; 2],
    scale: u32,
    expected: [Option<f64>; 2],
    bounds: &[[i32; 2]],
    looser: f64,
) {
    for (index, &[q31, q15]) in bounds.iter().enumerate() {
        let iterations = 4 * (index as u32 + 1);
        let results = function.of(args, scale, iterations).unwrap().words(true).unwrap();
        for (result, expected) in results.into_iter().zip(expected) {
            let Some(expected) = expected else { continue };
            // Table 209: "An additional rounding error may be incurred, of up
            // to 2-16 for q15 format or 2-20 for q31 format."
            for (value, bound) in [
                (f64::from(result.to_q31()) / ONE_Q31, 2_f64.powi(q31) + 2_f64.powi(-20)),
                (f64::from(result.to_q15()) / 32768.0, 2_f64.powi(q15) + 2_f64.powi(-16)),
            ] {
                let error = (value - expected).abs();
                let error = if result.wraps { error.min(2.0 - error) } else { error };
                assert!(
                    error <= bound * looser,
                    "{function:?} of {args:x?} after {iterations}: {value} and not {expected}"
                );
            }
        }
    }
}

/// RM0456 rev 7 tables 197, 198 and 209.
#[test]
fn the_cosine_and_the_sine_are_within_the_bounds_of_the_manual() {
    for arg1 in arguments(Function::Cosine, 0, 400) {
        for modulus in [i32::MAX, 0x4000_0000, 0x1234_5678, 0] {
            let (sine, cosine) = (number(arg1) * PI).sin_cos();
            let [cosine, sine] = [cosine, sine].map(|value| Some(value * number(modulus)));
            let args = [arg1, modulus];
            check(Function::Cosine, args, 0, [cosine, sine], &CIRCULAR_BOUNDS, 1.0);
            check(Function::Sine, args, 0, [sine, cosine], &CIRCULAR_BOUNDS, 1.0);
        }
    }
}

/// RM0456 rev 7 tables 199, 200 and 209, for "modulus > 0.5". "If |v| > 1 the
/// result in RES2 is saturated to 1."
#[test]
fn the_phase_and_the_modulus_are_within_the_bounds_of_the_manual() {
    for step in 0..400 {
        let angle = f64::from(step) / 200.0 * PI;
        for modulus in [0.51, 0.75, 0.999, 1.3] {
            let args = [angle.cos(), angle.sin()]
                .map(|value| (value * modulus * ONE_Q31).clamp(-ONE_Q31, ONE_Q31 - 1.0) as i32);
            let [x, y] = args.map(number);
            let phase = Some(y.atan2(x) / PI);
            let modulus = Some(x.hypot(y).min(number(i32::MAX)));
            check(Function::Phase, args, 0, [phase, modulus], &CIRCULAR_BOUNDS, 1.0);
            check(Function::Modulus, args, 0, [modulus, phase], &CIRCULAR_BOUNDS, 1.0);
        }
    }
}

/// RM0456 rev 7 tables 201 and 209: RES1 has 2⁻ⁿ too.
#[test]
fn the_arctangent_is_within_the_bounds_of_the_manual() {
    for scale in 0..8 {
        for arg1 in arguments(Function::Arctangent, scale, 200) {
            let factor = f64::from(1 << scale);
            let angle = (number(arg1) * factor).atan() / PI / factor;
            let expected = [Some(angle), None];
            check(Function::Arctangent, [arg1, 0], scale, expected, &CIRCULAR_BOUNDS, 1.0);
        }
    }
}

/// RM0456 rev 7 tables 202 to 204 and 209.
#[test]
fn the_hyperbolic_functions_are_within_the_bounds_of_the_manual() {
    for arg1 in arguments(Function::HyperbolicCosine, 1, 400) {
        let x = number(arg1) * 2.0;
        let [cosh, sinh] = [x.cosh(), x.sinh()].map(|value| Some(value / 2.0));
        check(Function::HyperbolicCosine, [arg1, 0], 1, [cosh, sinh], &HYPERBOLIC_BOUNDS, 1.0);
        check(Function::HyperbolicSine, [arg1, 0], 1, [sinh, cosh], &HYPERBOLIC_BOUNDS, 1.0);
    }
    for arg1 in arguments(Function::HyperbolicArctangent, 1, 400) {
        let expected = [Some((number(arg1) * 2.0).atanh() / 2.0), None];
        check(Function::HyperbolicArctangent, [arg1, 0], 1, expected, &HYPERBOLIC_BOUNDS, 1.0);
    }
}

/// RM0456 rev 7 tables 205, 206 and 209: RES1 is 2⁻⁽ⁿ⁺¹⁾ ln x.
#[test]
fn the_natural_logarithm_is_within_the_bounds_of_the_manual() {
    for scale in 1..=4 {
        let factor = f64::from(1 << scale);
        for arg1 in arguments(Function::NaturalLogarithm, scale, 200) {
            let expected = [Some((number(arg1) * factor).ln() / 2.0 / factor), None];
            let args = [arg1, 0];
            check(Function::NaturalLogarithm, args, scale, expected, &HYPERBOLIC_BOUNDS, 1.0);
        }
    }
}

/// RM0456 rev 7 tables 207 to 209: RES1 is 2⁻ⁿ √x.
#[test]
fn the_square_root_is_within_the_bounds_of_the_manual() {
    for scale in 0..=2 {
        let factor = f64::from(1 << scale);
        for arg1 in arguments(Function::SquareRoot, scale, 200) {
            let expected = [Some((number(arg1) * factor).sqrt() / factor), None];
            // "If a higher scaling factor is used, the achievable precision is
            // reduced proportionally."
            check(Function::SquareRoot, [arg1, 0], scale, expected, &ROOT_BOUNDS, factor);
        }
    }
}

/// RM0456 rev 7 section 25.4.1: PRECISION goes to 15, for 60 iterations.
#[test]
fn more_iterations_do_no_harm() {
    for function in FUNCTIONS {
        let scale = (0..8).find(|&scale| function.range(scale).is_some()).unwrap();
        for arg1 in arguments(function, scale, 50).filter(|&arg1| arg1 != 0) {
            let [short, long] = [24, 60].map(|iterations| {
                let results = function.of([arg1, 0x4000_0000], scale, iterations).unwrap();
                results.words(true).unwrap().map(|result| i64::from(result.to_q31()))
            });
            for (short, long) in short.into_iter().zip(long) {
                let apart = (short - long).abs();
                // 2⁻²⁰.
                assert!(apart.min((1 << 32) - apart) < 1 << 11, "{function:?} of {arg1:x}");
            }
        }
    }
}

/// The angles are those of the tangents 2⁻ⁱ.
#[test]
fn the_angles_are_those_of_the_iterations() {
    for shift in 1..FRACTION {
        let tangent = 2_f64.powi(-(shift as i32));
        let circular = tangent.atan() / PI * ONE as f64;
        let hyperbolic = tangent.atanh() * ONE as f64;
        for (mode, angle) in [(CIRCULAR, circular), (HYPERBOLIC, hyperbolic)] {
            assert!((mode.angle(shift) as f64 - angle).abs() <= 1.0, "{shift}");
        }
    }
    assert_eq!(CIRCULAR.angle(0), ONE / 4);
}

/// RM0456 rev 7 section 25.3.2: "values close to π may sometimes wrap to -π",
/// and a modulus above 1 "is saturated to 1".
#[test]
fn an_angle_of_1_wraps_and_another_number_saturates() {
    let angle = |value| Fixed { value, wraps: true };
    assert_eq!((angle(ONE).to_q31(), angle(ONE).to_q15()), (i32::MIN, i16::MIN));
    assert_eq!((angle(-ONE).to_q31(), angle(ONE - 1).to_q15()), (i32::MIN, i16::MIN));
    let number = Fixed::new;
    assert_eq!((number(ONE).to_q31(), number(2 * ONE).to_q15()), (i32::MAX, i16::MAX));
    assert_eq!((number(-ONE).to_q31(), number(-2 * ONE).to_q15()), (i32::MIN, i16::MIN));
}

/// RM0456 rev 7 tables 197 to 208: the ends of the ranges.
#[test]
fn an_argument_outside_its_range_is_refused() {
    let refusal = |function: Function, args, scale| match function.of(args, scale, 24) {
        Err(PeripheralFault::Unmodelled { what }) => what,
        other => panic!("{function:?} of {args:x?}: {other:?}"),
    };
    let outside = "an argument outside the range of the function of the CORDIC";
    for function in FUNCTIONS {
        for scale in 0..8 {
            let Some((first, last)) = function.range(scale) else {
                let what = "a scale that the function of the CORDIC does not have";
                assert_eq!(refusal(function, [0x4000_0000, 0], scale), what);
                continue;
            };
            for arg1 in [first, last] {
                function.of([arg1, 0], scale, 24).unwrap();
            }
            for arg1 in [first.checked_sub(1), last.checked_add(1)].into_iter().flatten() {
                assert_eq!(refusal(function, [arg1, 0], scale), outside);
            }
        }
    }
    for function in [Function::Cosine, Function::Sine] {
        assert_eq!(refusal(function, [0, -1], 0), outside);
    }
    // The scales of each, by the tables.
    let scales = FUNCTIONS.map(|function| {
        (0..8).filter(|&scale| function.range(scale).is_some()).collect::<Vec<_>>()
    });
    let [circular, one] = [vec![0], vec![1]];
    let expected: [Vec<u32>; 10] = [
        circular.clone(),
        circular.clone(),
        circular.clone(),
        circular,
        (0..8).collect(),
        one.clone(),
        one.clone(),
        one,
        (1..5).collect(),
        (0..3).collect(),
    ];
    assert_eq!(scales, expected);
}
