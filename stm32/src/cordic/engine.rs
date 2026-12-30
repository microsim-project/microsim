//! The functions of the CORDIC by its iterations: RM0456 rev 7 sections 25.3.1
//! to 25.3.5.
//!
//! An iteration turns a vector by an angle whose tangent is a power of two, in
//! circular mode, or moves it along a hyperbola by such an angle. In rotation
//! mode, the angle left goes to 0, and in vectoring mode the vector's y does.
//! The iterations change the vector's length by a known factor, which the
//! model takes for as many iterations as there can be.
//!
//! An angle in circular mode is in half turns, so that π is 1.

use std::f64::consts::FRAC_1_PI;

use microsim_core::PeripheralFault;

/// The fractional bits of a [`Fixed`].
const FRACTION: u32 = 32;
const ONE: i64 = 1 << FRACTION;

/// A number of the engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fixed {
    value: i64,
    /// It is an angle, for which 1 and -1 are the same.
    wraps: bool,
}

impl Fixed {
    fn new(value: i64) -> Fixed {
        Fixed { value, wraps: false }
    }

    /// It rounded to `bits` fractional bits, within [-1, 1).
    fn rounded(self, bits: u32) -> i64 {
        let drop = FRACTION - bits;
        let value = (self.value + (1 << (drop - 1))) >> drop;
        let one = 1 << bits;
        match value >= one {
            // Section 25.3.2: "values close to π may sometimes wrap to -π".
            true if self.wraps => value - 2 * one,
            true => one - 1,
            false => value.max(-one),
        }
    }

    pub fn to_q31(self) -> i32 {
        self.rounded(31) as i32
    }

    pub fn to_q15(self) -> i16 {
        self.rounded(15) as i16
    }
}

/// RES1 and RES2, of which the phase of a vector of length 0 is `None`.
#[derive(Clone, Copy, Debug)]
pub struct Results([Option<Fixed>; 2]);

impl Results {
    /// Both, where RES2 counts only if it `is_read`.
    pub fn words(self, is_read: bool) -> Option<[Fixed; 2]> {
        let [res1, res2] = self.0;
        let res2 = if is_read { res2? } else { Fixed::new(0) };
        Some([res1?, res2])
    }
}

/// The functions, by FUNC (section 25.4.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Function {
    Cosine,
    Sine,
    Phase,
    Modulus,
    Arctangent,
    HyperbolicCosine,
    HyperbolicSine,
    HyperbolicArctangent,
    NaturalLogarithm,
    SquareRoot,
}

const FUNCTIONS: [Function; 10] = [
    Function::Cosine,
    Function::Sine,
    Function::Phase,
    Function::Modulus,
    Function::Arctangent,
    Function::HyperbolicCosine,
    Function::HyperbolicSine,
    Function::HyperbolicArctangent,
    Function::NaturalLogarithm,
    Function::SquareRoot,
];

/// A number in q1.31.
const fn q31(value: f64) -> i32 {
    (value * (1_u32 << 31) as f64) as i32
}

impl Function {
    pub fn new(func: u32) -> Option<Function> {
        FUNCTIONS.get(func as usize).copied()
    }

    /// Whether it uses ARG2 (table 196).
    pub fn takes_two(self) -> bool {
        matches!(self, Function::Cosine | Function::Sine | Function::Phase | Function::Modulus)
    }

    /// The values of ARG1 that it takes with `scale`, the first and the last,
    /// or `None` if it does not have the scale.
    fn range(self, scale: u32) -> Option<(i32, i32)> {
        let below = |value| q31(value) - 1;
        Some(match (self, scale) {
            // Tables 197 to 201.
            (Function::Cosine | Function::Sine | Function::Phase | Function::Modulus, 0)
            | (Function::Arctangent, _) => (i32::MIN, i32::MAX),
            // Tables 202 to 204.
            (Function::HyperbolicCosine | Function::HyperbolicSine, 1) => (-q31(0.559), q31(0.559)),
            (Function::HyperbolicArctangent, 1) => (-q31(0.403), q31(0.403)),
            // Tables 206 and 208.
            (Function::NaturalLogarithm, 1) => (q31(0.0535), below(0.5)),
            (Function::NaturalLogarithm, 2) => (q31(0.25), below(0.75)),
            (Function::NaturalLogarithm, 4) => (q31(0.4375), q31(0.584)),
            (Function::SquareRoot, 0) => (q31(0.027), below(0.75)),
            (Function::NaturalLogarithm, 3) | (Function::SquareRoot, 1) => {
                (q31(0.375), below(0.875))
            }
            (Function::SquareRoot, 2) => (q31(0.4375), q31(0.585)),
            _ => return None,
        })
    }

    /// Its results for ARG1 and ARG2 in q1.31 after `iterations`.
    pub fn of(
        self,
        [arg1, arg2]: [i32; 2],
        scale: u32,
        iterations: u32,
    ) -> Result<Results, PeripheralFault> {
        let refused = |what| Err(PeripheralFault::Unmodelled { what });
        let Some((first, last)) = self.range(scale) else {
            return refused("a scale that the function of the CORDIC does not have");
        };
        // Tables 197 and 198: the modulus is in [0, 1].
        let is_polar = matches!(self, Function::Cosine | Function::Sine);
        if arg1 < first || arg1 > last || is_polar && arg2 < 0 {
            return refused("an argument outside the range of the function of the CORDIC");
        }
        let [a, b] = [arg1, arg2].map(|arg| i64::from(arg) << (FRACTION - 31));
        // The argument without its scale.
        let v = a << scale;
        let fixed = |value: i64| Some(Fixed::new(value));
        Ok(Results(match self {
            Function::Cosine | Function::Sine => {
                let [cosine, sine] = polar(a, b, iterations).map(fixed);
                if self == Function::Cosine { [cosine, sine] } else { [sine, cosine] }
            }
            Function::Phase | Function::Modulus => {
                let (modulus, phase) = rectangular(a, b, iterations);
                let phase = (arg1 != 0 || arg2 != 0).then_some(Fixed { value: phase, wraps: true });
                if self == Function::Phase {
                    [phase, fixed(modulus)]
                } else {
                    [fixed(modulus), phase]
                }
            }
            Function::Arctangent => {
                [fixed(CIRCULAR.vector([ONE, v], iterations)[1] >> scale), fixed(0)]
            }
            Function::HyperbolicCosine | Function::HyperbolicSine => {
                let results = HYPERBOLIC.rotate([HYPERBOLIC.gain, 0], v, iterations);
                let [cosh, sinh] = results.map(|value| fixed(value >> scale));
                if self == Function::HyperbolicCosine { [cosh, sinh] } else { [sinh, cosh] }
            }
            Function::HyperbolicArctangent => {
                [fixed(HYPERBOLIC.vector([ONE, v], iterations)[1] >> scale), fixed(0)]
            }
            Function::NaturalLogarithm => {
                // ln v is 2 atanh((v - 1) / (v + 1)).
                let half = HYPERBOLIC.vector([v + ONE, v - ONE], iterations)[1];
                [fixed(half >> scale), fixed(0)]
            }
            Function::SquareRoot => {
                // √v is √((v + ¼)² - (v - ¼)²).
                let [root, _] = HYPERBOLIC.vector([v + ONE / 4, v - ONE / 4], iterations);
                [fixed(root >> scale), fixed(0)]
            }
        }))
    }
}

/// The cosine and the sine of `angle` times `modulus`.
fn polar(angle: i64, modulus: i64, iterations: u32) -> [i64; 2] {
    // The iterations reach a little more than a quarter turn to each side.
    let turn = match angle {
        _ if angle > ONE / 2 => -ONE,
        _ if angle < -ONE / 2 => ONE,
        _ => 0,
    };
    let start = scaled(CIRCULAR.gain, modulus);
    let results = CIRCULAR.rotate([start, 0], angle + turn, iterations);
    if turn == 0 { results } else { results.map(|value| -value) }
}

/// The modulus and the phase of the vector `[x, y]`.
fn rectangular(x: i64, y: i64, iterations: u32) -> (i64, i64) {
    let (vector, turn) = match (x < 0, y < 0) {
        (false, _) => ([x, y], 0),
        (true, false) => ([-x, -y], ONE),
        (true, true) => ([-x, -y], -ONE),
    };
    let [modulus, phase] = CIRCULAR.vector(vector, iterations);
    (modulus, phase + turn)
}

fn scaled(a: i64, b: i64) -> i64 {
    ((i128::from(a) * i128::from(b)) >> FRACTION) as i64
}

/// A mode of the engine.
struct Mode {
    is_hyperbolic: bool,
    /// One by what the iterations multiply a vector's length with.
    gain: i64,
    /// The angle of the iteration that shifts by each number of bits.
    angles: [i64; FRACTION as usize],
}

const CIRCULAR: &Mode =
    &Mode { is_hyperbolic: false, gain: fixed(0.607_252_935_008_881_3), angles: angles(false) };
const HYPERBOLIC: &Mode =
    &Mode { is_hyperbolic: true, gain: fixed(1.207_497_067_763_072_2), angles: angles(true) };

const fn fixed(value: f64) -> i64 {
    (value * ONE as f64) as i64
}

/// The angles whose tangents are 2⁻ⁱ, in half turns, or whose hyperbolic
/// tangents are, by their series.
const fn angles(is_hyperbolic: bool) -> [i64; FRACTION as usize] {
    const BITS: u32 = 60;
    let mut angles = [0; FRACTION as usize];
    // An eighth of a turn. There is no hyperbolic angle for 1.
    angles[0] = if is_hyperbolic { 0 } else { ONE / 4 };
    let mut shift = 1;
    while shift < FRACTION {
        let (mut sum, mut power) = (0_i64, 1);
        while power * shift < BITS {
            let term = (1 << BITS) >> (power * shift);
            let term = term / power as i64;
            sum += if is_hyperbolic || power % 4 == 1 { term } else { -term };
            power += 2;
        }
        let unit = if is_hyperbolic { 1.0 } else { FRAC_1_PI };
        angles[shift as usize] = (sum as f64 * unit / (1_u64 << (BITS - FRACTION)) as f64) as i64;
        shift += 1;
    }
    angles
}

impl Mode {
    /// The shifts of the first `iterations`. In hyperbolic mode they start at 1
    /// and repeat 4 and 13, without which they do not reach every angle. The
    /// next to repeat, 40, is beyond the bits of [`Fixed`].
    fn shifts(&self, iterations: u32) -> impl Iterator<Item = u32> + '_ {
        let repeats = |shift: u32| self.is_hyperbolic && matches!(shift, 4 | 13);
        let shifts = u32::from(self.is_hyperbolic)..;
        let shifts =
            shifts.flat_map(move |shift| (0..=u32::from(repeats(shift))).map(move |_| shift));
        shifts.take(iterations as usize)
    }

    /// Turn `[x, y]` on by the angle of `shift`, or back.
    fn turn(&self, [x, y]: [i64; 2], shift: u32, on: bool) -> [i64; 2] {
        let sign = if on { 1 } else { -1 };
        let (dx, dy) = (sign * (y >> shift), sign * (x >> shift));
        [if self.is_hyperbolic { x + dx } else { x - dx }, y + dy]
    }

    fn angle(&self, shift: u32) -> i64 {
        self.angles.get(shift as usize).copied().unwrap_or(0)
    }

    /// Turn `vector` by `angle`.
    fn rotate(&self, mut vector: [i64; 2], mut angle: i64, iterations: u32) -> [i64; 2] {
        for shift in self.shifts(iterations) {
            let on = angle >= 0;
            vector = self.turn(vector, shift, on);
            angle -= if on { self.angle(shift) } else { -self.angle(shift) };
        }
        vector
    }

    /// The length of `vector` and its angle, by turning it to an angle of 0.
    fn vector(&self, mut vector: [i64; 2], iterations: u32) -> [i64; 2] {
        let mut angle = 0;
        for shift in self.shifts(iterations) {
            let on = vector[1] < 0;
            vector = self.turn(vector, shift, on);
            angle += if on { -self.angle(shift) } else { self.angle(shift) };
        }
        [scaled(vector[0], self.gain), angle]
    }
}

#[cfg(test)]
mod tests;
