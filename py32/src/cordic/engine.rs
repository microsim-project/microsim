//! The CORDIC's iterations and the square root: PY32F031 Reference Manual V0.6
//! sections 31.3.1 to 31.3.3.
//!
//! The engine has 24 bits, in q1.23. An angle is in units of π. Iteration `i`
//! turns the vector by the angle whose tangent is 2⁻ⁱ, by shifts and additions
//! that round down.

use std::f64::consts::FRAC_1_PI;

/// The fractional bits of the engine's numbers.
pub const FRACTION: u32 = 23;
pub const ONE: i64 = 1 << FRACTION;

/// "The number of CORDIC iterations can be configured from 1 to 24" (section
/// 31.2).
pub const ITERATIONS: usize = 24;

/// What the vector starts with in rotation mode, 1 by the gain of the
/// iterations (section 31.3.2.1). The block diagram has it as 19898 in 16 bits.
const START: i64 = (0.607_252_935_008_881_3 * ONE as f64) as i64;

/// The angles whose tangents are 2⁻ⁱ, to the nearest, as those of the block
/// diagram's table in 16 bits are.
const ANGLES: [i64; ITERATIONS] = angles();

const fn angles() -> [i64; ITERATIONS] {
    let mut angles = [0; ITERATIONS];
    // An eighth of a turn, for which the series below converges too slowly.
    angles[0] = ONE / 4;
    let mut shift = 1;
    while shift < ITERATIONS {
        let tangent = 1.0 / (1_u64 << shift) as f64;
        let (mut sum, mut power, mut term) = (0.0, 1, tangent);
        while power < 60 {
            sum += term / power as f64;
            term = -term * tangent * tangent;
            power += 2;
        }
        angles[shift] = (sum * FRAC_1_PI * ONE as f64 + 0.5) as i64;
        shift += 1;
    }
    angles
}

/// Turn `[x, y]` by the angle of `shift`, or back by it.
fn turn([x, y]: [i64; 2], shift: usize, on: bool) -> [i64; 2] {
    let (dx, dy) = (y >> shift, x >> shift);
    if on { [x - dx, y + dy] } else { [x + dx, y - dy] }
}

/// The sine and the cosine of `angle`, which is in [-1, 1).
pub fn sine_and_cosine(angle: i64, iterations: usize) -> [i64; 2] {
    // "In the engine, any angle Z to [0, π/2] is first processed".
    let size = angle.abs();
    let is_obtuse = size > ONE / 2;
    let mut left = if is_obtuse { ONE - size } else { size };
    let mut vector = [START, 0];
    for (shift, step) in ANGLES.iter().enumerate().take(iterations) {
        let on = left >= 0;
        vector = turn(vector, shift, on);
        left -= if on { *step } else { -step };
    }
    let [cosine, sine] = vector;
    let signed = |value: i64, is_negative| if is_negative { -value } else { value };
    [signed(sine, angle < 0), signed(cosine, is_obtuse)].map(|value| value.clamp(-ONE, ONE - 1))
}

/// The arctangent of y by x and the modulus of the vector `[x, y]`, or `None`
/// if the vector outgrows the engine. The modulus has the gain of the
/// iterations (section 31.3.2.3).
///
/// The block diagram of section 31.3.1 has the signs of the coordinates go to
/// the "final treatment" of the angle, so that a vector below the x axis gives
/// the angle of the one above it, negated.
pub fn arctangent_and_modulus([x, y]: [i64; 2], iterations: usize) -> Option<[i64; 2]> {
    let (mut vector, mut angle) = ([x, y.abs()], 0);
    for (shift, step) in ANGLES.iter().enumerate().take(iterations) {
        let on = vector[1] <= 0;
        vector = turn(vector, shift, on);
        angle -= if on { *step } else { -step };
        if vector[0] >= ONE {
            return None;
        }
    }
    Some([if y < 0 { -angle } else { angle }, vector[0]])
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;

    /// Section 31.3.1: the table of the block diagram, which has 16 bits.
    #[test]
    fn the_angles_are_those_of_the_block_diagram() {
        let table = [8192, 4836, 2555, 1297, 651, 326, 163, 81, 41, 20, 10, 5, 3, 1, 1, 0];
        let rounded = |angle: i64| (angle + (1 << 7)) >> 8;
        assert_eq!(ANGLES[..16].iter().map(|&angle| rounded(angle)).collect::<Vec<_>>(), table);
        assert_eq!(START >> 8, 19_898);
    }

    /// The largest error of the sines and cosines of angles that are multiples
    /// of 2⁻¹⁵, or lie between them.
    fn largest_error(iterations: usize, is_half: bool) -> f64 {
        let angles = (-ONE..ONE).step_by(if is_half { 256 } else { 257 });
        let errors = angles.flat_map(|angle| {
            let (sine, cosine) = (angle as f64 / ONE as f64 * PI).sin_cos();
            let results = sine_and_cosine(angle, iterations);
            let value = |result: i64| match is_half {
                true => (result >> 8) as f64 / f64::from(1 << 15),
                false => result as f64 / ONE as f64,
            };
            [(value(results[0]) - sine).abs(), (value(results[1]) - cosine).abs()]
        });
        errors.fold(0.0, f64::max)
    }

    /// Section 31.3.2.2: the figure of the largest error by the number of
    /// iterations, read off to about a fifth.
    #[test]
    fn sines_are_as_far_off_as_the_manual_has_it() {
        for (iterations, is_half, figure) in [
            (1, false, 0.7),
            (4, false, 0.125),
            (8, false, 8e-3),
            (12, false, 5e-4),
            (16, false, 3.1e-5),
            (20, false, 3.5e-6),
            (24, false, 2.2e-6),
            (12, true, 5e-4),
            (16, true, 6e-5),
            (24, true, 3.1e-5),
        ] {
            let error = largest_error(iterations, is_half);
            let ratio = error / figure;
            assert!((0.5..1.5).contains(&ratio), "{iterations}, {is_half}: {error:e}, {figure:e}");
        }
    }

    /// Section 31.3.2.4: the figures of the errors by radius, in units of 2⁻²³,
    /// have samples of up to 6 for the arctangent from the radius of 2²² on
    /// that it recommends, and of up to 17 for the modulus. The model's lowest
    /// bits are its own, so that it may be off by one more.
    #[test]
    fn arctangents_and_moduli_are_as_close_as_the_manual_has_them() {
        let gain = ONE as f64 / START as f64;
        for step in 0..4000_u32 {
            let (y, x) = (f64::from(step) / 4001.0 * PI - PI / 2.0).sin_cos();
            let radius = f64::from(1 << 22) + f64::from(step) * 200.0;
            let vector = [x, y].map(|value| (value * radius) as i64);
            let [x, y] = vector.map(|value| value as f64);
            let [angle, modulus] = arctangent_and_modulus(vector, ITERATIONS).unwrap();
            let off = angle as f64 - y.atan2(x) / PI * ONE as f64;
            assert!(off.abs() < 7.0, "{vector:?}: {off}");
            let off = modulus as f64 - x.hypot(y) * gain;
            assert!(off.abs() < 18.0, "{vector:?}: {off}");
        }
    }
}
