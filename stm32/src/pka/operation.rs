//! The operations of the PKA: RM0456 rev 7 sections 53.4.2 to 53.4.20.
//!
//! The addresses are those of the tables there.

use microsim_core::PeripheralFault;
use num_bigint::BigUint;

use super::curve::{Curve, Point};
use super::memory::{Memory, Output, words_64};
use super::{refused, times};

/// The codes of the results.
const OK: u32 = 0xD60D;
const FAILED: u32 = 0xCBC9;
/// Not on the curve, at infinity, not verified, or r = 0.
const NO: u32 = 0xA3B7;
/// A coordinate that is not smaller than p, or s = 0.
const TOO_LARGE: u32 = 0xF946;
const EQUAL: u32 = 0xED2C;
const GREATER: u32 = 0x7AF8;
const LESS: u32 = 0x916A;

/// The largest operands, section 53.3.4.
const RSA: u32 = 4160;
const ECC: u32 = 640;

/// MODE in PKA_CR, tables 493 and 494.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Operation {
    Exponentiation,
    MontgomeryParameter,
    FastExponentiation,
    ProtectedExponentiation,
    Crt,
    Inversion,
    Addition,
    Subtraction,
    Multiplication,
    Comparison,
    Reduction,
    ModularAddition,
    ModularSubtraction,
    MontgomeryMultiplication,
    ScalarMultiplication,
    CompleteAddition,
    Sign,
    Verify,
    Ladder,
    PointCheck,
    ToAffine,
}

/// What an operation does.
#[derive(Clone, Debug)]
pub struct Outcome {
    pub cycles: u64,
    pub outputs: Vec<Output>,
    /// An operand that it uses for something else, with its length.
    pub spoilt: Option<(u32, u32)>,
}

impl Outcome {
    fn new(cycles: u64, outputs: Vec<Output>) -> Outcome {
        Outcome { cycles, outputs, spoilt: None }
    }
}

type Result<T> = std::result::Result<T, PeripheralFault>;

impl Operation {
    pub fn from_mode(mode: u32) -> Option<Operation> {
        Some(match mode {
            0x00 => Operation::Exponentiation,
            0x01 => Operation::MontgomeryParameter,
            0x02 => Operation::FastExponentiation,
            0x03 => Operation::ProtectedExponentiation,
            0x07 => Operation::Crt,
            0x08 => Operation::Inversion,
            0x09 => Operation::Addition,
            0x0A => Operation::Subtraction,
            0x0B => Operation::Multiplication,
            0x0C => Operation::Comparison,
            0x0D => Operation::Reduction,
            0x0E => Operation::ModularAddition,
            0x0F => Operation::ModularSubtraction,
            0x10 => Operation::MontgomeryMultiplication,
            0x20 => Operation::ScalarMultiplication,
            0x23 => Operation::CompleteAddition,
            0x24 => Operation::Sign,
            0x26 => Operation::Verify,
            0x27 => Operation::Ladder,
            0x28 => Operation::PointCheck,
            0x2F => Operation::ToAffine,
            _ => return None,
        })
    }

    /// Whether the PKA clears its RAM after it, but for the results.
    pub fn is_protected(self) -> bool {
        use Operation::{ProtectedExponentiation, ScalarMultiplication, Sign};
        matches!(self, ProtectedExponentiation | ScalarMultiplication | Sign)
    }

    /// What it makes of the operands in `memory`.
    pub fn outcome(self, memory: &Memory) -> Result<Outcome> {
        match self {
            Operation::Exponentiation => exponentiation(memory, false),
            Operation::FastExponentiation => exponentiation(memory, true),
            Operation::MontgomeryParameter => montgomery_parameter(memory),
            Operation::ProtectedExponentiation => protected_exponentiation(memory),
            Operation::Crt => crt(memory),
            Operation::Inversion => inversion(memory),
            Operation::Reduction => reduction(memory),
            Operation::Addition
            | Operation::Subtraction
            | Operation::Multiplication
            | Operation::Comparison => arithmetic(self, memory),
            Operation::ModularAddition
            | Operation::ModularSubtraction
            | Operation::MontgomeryMultiplication => modular(self, memory),
            Operation::ScalarMultiplication => scalar_multiplication(memory),
            Operation::CompleteAddition => complete_addition(memory),
            Operation::Sign => sign(memory),
            Operation::Verify => verify(memory),
            Operation::Ladder => ladder(memory),
            Operation::PointCheck => point_check(memory),
            Operation::ToAffine => to_affine(memory),
        }
    }
}

/// `value`, which is to be smaller than `modulus`.
fn below(value: BigUint, modulus: &BigUint) -> Result<BigUint> {
    if value < *modulus {
        return Ok(value);
    }
    refused("an operand of the PKA that is not smaller than its modulus")
}

/// `value`, which is to be neither 0 nor `modulus` or more.
fn within(value: BigUint, modulus: &BigUint) -> Result<BigUint> {
    if value == BigUint::ZERO {
        return refused("an operand of the PKA that is 0, which the operation does not take");
    }
    below(value, modulus)
}

fn modulus(memory: &Memory, at: u32, bits: u32) -> Result<BigUint> {
    let modulus = memory.operand(at, bits)?;
    if modulus <= BigUint::from(1_u32) {
        return refused("a modulus of 0 or 1 in the PKA's RAM");
    }
    Ok(modulus)
}

fn odd_modulus(memory: &Memory, at: u32, bits: u32) -> Result<BigUint> {
    let modulus = modulus(memory, at, bits)?;
    if !modulus.bit(0) {
        return refused("an even modulus in the PKA's RAM, for an operation that needs an odd one");
    }
    Ok(modulus)
}

fn inverse(value: &BigUint, modulus: &BigUint) -> Result<BigUint> {
    match value.modinv(modulus) {
        Some(inverse) => Ok(inverse),
        None => refused("a number for the PKA to invert that has no inverse"),
    }
}

/// R for a modulus of `bits`: no document has it.
///
/// ST has given 2 to the power of 32 for each word of 32 bits for the "32 bit
/// PKAs" of other series, on its forum. This one "processes 64-bit words"
/// (section 53.4.1).
// TODO: measure on hardware with a modulus of an odd number of words of 32
// bits, for which the two differ.
fn montgomery_r(bits: u32) -> BigUint {
    BigUint::from(1_u32) << (64 * words_64(bits))
}

fn montgomery_r2(bits: u32, modulus: &BigUint) -> BigUint {
    let r = montgomery_r(bits);
    &r * &r % modulus
}

/// Check the Montgomery parameter at `at`, without which results are wrong.
fn montgomery_check(memory: &Memory, at: u32, bits: u32, modulus: &BigUint) -> Result<()> {
    if memory.operand(at, bits)? == montgomery_r2(bits, modulus) {
        return Ok(());
    }
    refused("a Montgomery parameter in the PKA's RAM that is not that of the modulus")
}

/// Table 496.
fn montgomery_parameter(memory: &Memory) -> Result<Outcome> {
    let bits = memory.length(0x408, RSA)?;
    let n = odd_modulus(memory, 0x1088, bits)?;
    let output = Output::new(0x620, &montgomery_r2(bits, &n), bits);
    Ok(Outcome::new(times::montgomery_parameter(bits), vec![output]))
}

/// Tables 497 to 499.
fn modular(operation: Operation, memory: &Memory) -> Result<Outcome> {
    let bits = memory.length(0x408, RSA)?;
    let is_montgomery = operation == Operation::MontgomeryMultiplication;
    let n = if is_montgomery { odd_modulus } else { modulus }(memory, 0x1088, bits)?;
    let a = below(memory.operand(0xA50, bits)?, &n)?;
    let b = below(memory.operand(0xC68, bits)?, &n)?;
    let (result, cycles) = match operation {
        Operation::ModularAddition => ((a + b) % n, times::addition(bits)),
        Operation::ModularSubtraction => ((a + &n - b) % n, times::addition(bits)),
        _ => {
            let r = inverse(&(montgomery_r(bits) % &n), &n)?;
            (a * b % &n * r % n, times::multiplication(bits))
        }
    };
    Ok(Outcome::new(cycles, vec![Output::new(0xE78, &result, bits)]))
}

/// Tables 500 and 501.
fn exponentiation(memory: &Memory, is_fast: bool) -> Result<Outcome> {
    let (exponent_bits, bits) = (memory.length(0x400, RSA)?, memory.length(0x408, RSA)?);
    let n = odd_modulus(memory, 0x1088, bits)?;
    let a = below(memory.operand(0xC68, bits)?, &n)?;
    let e = below(memory.operand(0xE78, exponent_bits)?, &n)?;
    let mut cycles = times::exponentiation(bits, exponent_bits, e.count_ones());
    let mut outputs = vec![Output::new(0x838, &a.modpow(&e, &n), bits)];
    if is_fast {
        montgomery_check(memory, 0x620, bits, &n)?;
    } else {
        cycles += times::montgomery_parameter(bits);
        outputs.push(Output::new(0x620, &montgomery_r2(bits, &n), bits));
    }
    // The tables have A as "IN/OUT", and not what is there afterwards.
    Ok(Outcome { cycles, outputs, spoilt: Some((0xC68, bits)) })
}

/// Table 502.
///
/// The hardware hides the exponent with multiples of phi, with which the result
/// is the same. So is it here, but for a phi that is wrong.
fn protected_exponentiation(memory: &Memory) -> Result<Outcome> {
    let (exponent_bits, bits) = (memory.length(0x400, 4096)?, memory.length(0x408, 4096)?);
    let n = odd_modulus(memory, 0x838, bits)?;
    let a = below(memory.operand(0x16C8, bits)?, &n)?;
    let e = below(memory.operand(0x14B8, exponent_bits)?, &n)?;
    let phi = below(memory.operand(0xC68, bits)?, &n)?;
    let result = a.modpow(&(e + phi), &n);
    let outputs = vec![Output::new(0x838, &result, bits), Output::code(0x1298, OK)];
    Ok(Outcome::new(times::protected_exponentiation(bits, exponent_bits), outputs))
}

/// Table 503.
fn inversion(memory: &Memory) -> Result<Outcome> {
    let bits = memory.length(0x408, RSA)?;
    let n = odd_modulus(memory, 0xC68, bits)?;
    let a = below(memory.operand(0xA50, bits)?, &n)?;
    let output = Output::new(0xE78, &inverse(&a, &n)?, bits);
    Ok(Outcome::new(times::to_affine(bits), vec![output]))
}

/// Table 504.
fn reduction(memory: &Memory) -> Result<Outcome> {
    let (operand_bits, bits) = (memory.length(0x400, RSA)?, memory.length(0x408, RSA)?);
    let n = odd_modulus(memory, 0xC68, bits)?;
    let a = memory.operand(0xA50, operand_bits)?;
    Ok(Outcome::new(times::multiplication(operand_bits), vec![Output::new(0xE78, &(a % n), bits)]))
}

/// Tables 505 to 508.
fn arithmetic(operation: Operation, memory: &Memory) -> Result<Outcome> {
    let bits = memory.length(0x408, RSA)?;
    let (a, b) = (memory.operand(0xA50, bits)?, memory.operand(0xC68, bits)?);
    let addition = times::addition(bits);
    let (output, cycles) = match operation {
        Operation::Addition => {
            // "ROS + 1" words.
            let mut output = Output::new(0xE78, &(a + b), bits);
            output.words.resize(2 * (words_64(bits) + 2), 0);
            (output, addition)
        }
        Operation::Subtraction => (difference(&a, &b, bits), addition),
        Operation::Multiplication => {
            let mut output = Output::new(0xE78, &(a * b), 2 * bits);
            output.words.resize(4 * (words_64(bits) + 1), 0);
            (output, times::multiplication(bits))
        }
        _ => {
            let code = match a.cmp(&b) {
                std::cmp::Ordering::Equal => EQUAL,
                std::cmp::Ordering::Greater => GREATER,
                std::cmp::Ordering::Less => LESS,
            };
            (Output::code(0xE78, code), addition)
        }
    };
    Ok(Outcome::new(cycles, vec![output]))
}

/// Table 506: a - b.
///
/// If it is negative it is in two's complement, and "the 32-bit word following
/// the most significant word of the output is 0xFFFF FFFF". Section 53.4.10 has
/// the power of 2 that is added as int(M / 32) × 32 + 1, if M is no multiple of
/// 32, which does not leave room for the bits above that. The model has it as
/// all the words that M takes.
fn difference(a: &BigUint, b: &BigUint, bits: u32) -> Output {
    if a >= b {
        return Output::new(0xE78, &(a - b), bits);
    }
    let count = bits.div_ceil(32);
    let mut output = Output::new(0xE78, &((BigUint::from(1_u32) << (32 * count)) + a - b), bits);
    output.words[count as usize] = u32::MAX;
    output
}

/// Table 509. The operands of the primes have half the length.
fn crt(memory: &Memory) -> Result<Outcome> {
    let bits = memory.length(0x408, RSA)?;
    let half = bits.div_ceil(2);
    let p = odd_modulus(memory, 0xB60, half)?;
    let q = odd_modulus(memory, 0x1088, half)?;
    let dp = within(memory.operand(0x730, half)?, &p)?;
    let dq = within(memory.operand(0xE78, half)?, &q)?;
    let inverse = within(memory.operand(0x948, half)?, &p)?;
    let a = memory.operand(0x12A0, bits)?;
    if a == BigUint::ZERO {
        return refused("an operand of the PKA that is 0, which the operation does not take");
    }
    let (m1, m2) = (a.modpow(&dp, &p), a.modpow(&dq, &q));
    let h = inverse * (m1 + &p - &m2 % &p) % &p;
    let output = Output::new(0x838, &(m2 + h * q), bits);
    Ok(Outcome::new(times::crt(bits), vec![output]))
}

/// The curve of an operation, whose |a| and sign are at `a` and `sign`, and p
/// at `p`.
fn curve(memory: &Memory, bits: u32, [sign, a, p]: [u32; 3]) -> Result<Curve> {
    let p = odd_modulus(memory, p, bits)?;
    let a = below(memory.operand(a, bits)?, &p)?;
    let a = match memory.word(sign)? {
        0 => a,
        1 => (&p - a) % &p,
        _ => return refused("a sign of a curve's a in the PKA's RAM that is neither 0 nor 1"),
    };
    Ok(Curve { p, a })
}

/// The length of p: "8 < value", and the largest is in the times.
fn field_length(memory: &Memory, at: u32) -> Result<u32> {
    let bits = memory.length(at, ECC)?;
    if bits <= 8 {
        return refused("a length of a curve's modulus of 8 bits or less in the PKA's RAM");
    }
    Ok(bits)
}

fn coordinates<const N: usize>(
    memory: &Memory,
    bits: u32,
    curve: &Curve,
    at: [u32; N],
) -> Result<[BigUint; N]> {
    let mut coordinates = [const { BigUint::ZERO }; N];
    for (coordinate, at) in coordinates.iter_mut().zip(at) {
        *coordinate = below(memory.operand(at, bits)?, &curve.p)?;
    }
    Ok(coordinates)
}

fn jacobian(memory: &Memory, bits: u32, curve: &Curve, at: [u32; 3]) -> Result<Point> {
    let [x, y, z] = coordinates(memory, bits, curve, at)?;
    Ok(Point { x, y, z })
}

fn affine(curve: &Curve, point: &Point) -> Result<[BigUint; 2]> {
    match curve.to_affine(point) {
        Some(affine) => Ok(affine),
        None => refused("a modulus of a curve in the PKA's RAM that is not a prime"),
    }
}

/// Table 510.
fn point_check(memory: &Memory) -> Result<Outcome> {
    let bits = field_length(memory, 0x408)?;
    let curve = curve(memory, bits, [0x410, 0x418, 0x470])?;
    let b = below(memory.operand(0x520, bits)?, &curve.p)?;
    let (x, y) = (memory.operand(0x578, bits)?, memory.operand(0x5D0, bits)?);
    montgomery_check(memory, 0x4C8, bits, &curve.p)?;
    let code = if x >= curve.p || y >= curve.p {
        TOO_LARGE
    } else if curve.is_on(&b, &x, &y) {
        OK
    } else {
        NO
    };
    Ok(Outcome::new(times::point_check(bits), vec![Output::code(0x680, code)]))
}

/// What the multiplication and the signature share: the curve, the point and
/// the order, of tables 511 and 512.
struct Base {
    bits: u32,
    order_bits: u32,
    curve: Curve,
    b: BigUint,
    n: BigUint,
    k: BigUint,
    /// k times the point.
    product: Point,
}

impl Base {
    fn new(memory: &Memory) -> Result<Base> {
        let (order_bits, bits) = (memory.length(0x400, ECC)?, field_length(memory, 0x408)?);
        let curve = curve(memory, bits, [0x410, 0x418, 0x1088])?;
        let b = below(memory.operand(0x520, bits)?, &curve.p)?;
        let n = modulus(memory, 0xF88, order_bits)?;
        let k = below(memory.operand(0x12A0, order_bits)?, &n)?;
        let [x, y] = coordinates(memory, bits, &curve, [0x578, 0x470])?;
        if !curve.is_on(&b, &x, &y) {
            return refused(
                "a protected operation of the PKA with a point that is not on the curve, which is \
                 a tamper event",
            );
        }
        // The hardware hides k with multiples of n, with which the result is
        // the same. So is it here, but for an n that is not the point's order.
        let product = curve.multiple(&(&k + &n), &Point::affine(x, y));
        Ok(Base { bits, order_bits, curve, b, n, k, product })
    }
}

/// Table 511.
fn scalar_multiplication(memory: &Memory) -> Result<Outcome> {
    let Base { bits, curve, b, product, .. } = Base::new(memory)?;
    let ([x, y], code) = if product.is_infinity() {
        // Section 53.4.15: "a point at infinity (0, 0) if curve parameter b is
        // nonzero, (0, 1) otherwise". It has no error code for that. Embassy's
        // driver has one: "The engine reports the point at infinity as an
        // error".
        // TODO: measure on hardware.
        let y = u32::from(b == BigUint::ZERO);
        ([BigUint::ZERO, BigUint::from(y)], FAILED)
    } else {
        (affine(&curve, &product)?, OK)
    };
    let outputs =
        vec![Output::new(0x578, &x, bits), Output::new(0x5D0, &y, bits), Output::code(0x680, code)];
    Ok(Outcome::new(times::scalar_multiplication(bits), outputs))
}

/// Tables 512 to 514. The results are 0 if there is no signature.
fn sign(memory: &Memory) -> Result<Outcome> {
    let Base { bits, order_bits, curve, n, k, product, .. } = Base::new(memory)?;
    let z = memory.operand(0xFE8, order_bits)?;
    let d = within(memory.operand(0xF28, order_bits)?, &n)?;
    let cycles = times::sign(bits);
    let failed = |code| Ok(Outcome::new(cycles, vec![Output::code(0xFE0, code)]));
    if product.is_infinity() {
        return failed(NO);
    }
    let [x, y] = affine(&curve, &product)?;
    let r = &x % &n;
    if r == BigUint::ZERO {
        return failed(NO);
    }
    let s = inverse(&k, &n)? * (z + &r * d) % &n;
    if s == BigUint::ZERO {
        return failed(TOO_LARGE);
    }
    let outputs = vec![
        Output::new(0x730, &r, order_bits),
        Output::new(0x788, &s, order_bits),
        Output::new(0x1400, &x, bits),
        Output::new(0x1458, &y, bits),
        Output::code(0xFE0, OK),
    ];
    Ok(Outcome::new(cycles, outputs))
}

/// Tables 515 and 516. The curve's b is no operand, so that the PKA cannot see
/// whether the points are on it.
fn verify(memory: &Memory) -> Result<Outcome> {
    let (order_bits, bits) = (memory.length(0x408, ECC)?, field_length(memory, 0x4C8)?);
    let curve = curve(memory, bits, [0x468, 0x470, 0x4D0])?;
    let [x, y] = coordinates(memory, bits, &curve, [0x678, 0x6D0])?;
    let g = Point::affine(x, y);
    let [x, y] = coordinates(memory, bits, &curve, [0x12F8, 0x1350])?;
    let q = Point::affine(x, y);
    let n = modulus(memory, 0x1088, order_bits)?;
    // Section 53.3.5 has software check them, before the steps that the PKA
    // takes.
    let r = within(memory.operand(0x10E0, order_bits)?, &n)?;
    let s = within(memory.operand(0xC68, order_bits)?, &n)?;
    let z = memory.operand(0x13A8, order_bits)?;
    let w = inverse(&s, &n)?;
    let (u1, u2) = (z * &w % &n, &r * w % &n);
    let sum = curve.sum(&curve.multiple(&u1, &g), &curve.multiple(&u2, &q));
    let computed = if sum.is_infinity() {
        BigUint::ZERO
    } else {
        let [x, _] = affine(&curve, &sum)?;
        x % n
    };
    let code = if computed == r { OK } else { NO };
    let outputs = vec![Output::code(0x5D0, code), Output::new(0x578, &computed, order_bits)];
    Ok(Outcome::new(times::verify(bits), outputs))
}

/// Where the two points of tables 517 and 518 are.
const FIRST: [u32; 3] = [0x628, 0x680, 0x6D8];
const SECOND: [u32; 3] = [0x730, 0x788, 0x7E0];

/// Table 517.
///
/// A point has many triples of Jacobian coordinates, and no document has which
/// one the hardware gives. The one here is that of the model's formulas.
fn complete_addition(memory: &Memory) -> Result<Outcome> {
    let bits = field_length(memory, 0x408)?;
    let curve = curve(memory, bits, [0x410, 0x418, 0x470])?;
    let p = jacobian(memory, bits, &curve, FIRST)?;
    let sum = curve.sum(&p, &jacobian(memory, bits, &curve, SECOND)?);
    let outputs = vec![
        Output::new(0xD60, &sum.x, bits),
        Output::new(0xDB8, &sum.y, bits),
        Output::new(0xE10, &sum.z, bits),
    ];
    Ok(Outcome::new(times::complete_addition(bits), outputs))
}

/// The affine coordinates and the code of a point that may be at infinity: "If
/// the resulting point is the point at infinity (error code 0xA3B7), resulting
/// coordinate equals (0,0)."
fn point_outputs(affine: Option<[BigUint; 2]>, bits: u32, code_at: u32) -> Vec<Output> {
    let code = if affine.is_some() { OK } else { NO };
    let [x, y] = affine.unwrap_or_default();
    vec![Output::new(0x578, &x, bits), Output::new(0x5D0, &y, bits), Output::code(code_at, code)]
}

/// Table 518.
fn ladder(memory: &Memory) -> Result<Outcome> {
    let (order_bits, bits) = (memory.length(0x400, ECC)?, field_length(memory, 0x408)?);
    let curve = curve(memory, bits, [0x410, 0x418, 0x470])?;
    let (k, m) = (memory.operand(0x520, order_bits)?, memory.operand(0x578, order_bits)?);
    if k == BigUint::ZERO || m == BigUint::ZERO {
        return refused("an operand of the PKA that is 0, which the operation does not take");
    }
    let p = curve.multiple(&k, &jacobian(memory, bits, &curve, FIRST)?);
    let q = curve.multiple(&m, &jacobian(memory, bits, &curve, SECOND)?);
    let sum = curve.sum(&p, &q);
    let sum = if sum.is_infinity() { None } else { Some(affine(&curve, &sum)?) };
    Ok(Outcome::new(times::ladder(bits), point_outputs(sum, bits, 0x520)))
}

/// Table 519, of "homogeneous projective coordinates": (X / Z, Y / Z).
fn to_affine(memory: &Memory) -> Result<Outcome> {
    let bits = field_length(memory, 0x408)?;
    let p = odd_modulus(memory, 0x470, bits)?;
    montgomery_check(memory, 0x4C8, bits, &p)?;
    let coordinate = |at| below(memory.operand(at, bits)?, &p);
    let (x, y, z) = (coordinate(0xD60)?, coordinate(0xDB8)?, coordinate(0xE10)?);
    let affine = if z == BigUint::ZERO {
        None
    } else {
        let inverse = inverse(&z, &p)?;
        Some([x * &inverse % &p, y * inverse % p])
    };
    Ok(Outcome::new(times::to_affine(bits), point_outputs(affine, bits, 0x680)))
}
