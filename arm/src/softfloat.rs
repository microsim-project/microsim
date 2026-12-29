//! Single-precision arithmetic as the floating-point extension does it, with
//! the rounding modes, flush-to-zero, default NaN and the cumulative flags
//! of FPSCR (DDI 0403E.e A2.5.3 and A2.5.4). Host `f32` has none of these.
//!
//! Each operation follows the pseudocode of A2.5.4: it works out the exact
//! result, as an integer times a power of two, and rounds it once in
//! [`Fp::round`], which is FPRound(). Underflow is detected before rounding,
//! as the Cortex-M4 does (100166 0001-04 section 7.2.6). The FPU has no
//! traps (section 7.2.7), so an exception only sets its flag.

#[cfg(test)]
mod tests;

/// FPSCR's controls and cumulative flags (DDI 0403E.e A2.5.3).
pub(crate) const AHP: u32 = 1 << 26;
pub(crate) const DN: u32 = 1 << 25;
pub(crate) const FZ: u32 = 1 << 24;
pub(crate) const IDC: u32 = 1 << 7;
pub(crate) const IXC: u32 = 1 << 4;
pub(crate) const UFC: u32 = 1 << 3;
pub(crate) const OFC: u32 = 1 << 2;
pub(crate) const DZC: u32 = 1 << 1;
pub(crate) const IOC: u32 = 1 << 0;

/// The single-precision default NaN (DDI 0403E.e table A2-2).
pub(crate) const DEFAULT_NAN: u32 = 0x7FC0_0000;

/// The half-precision default NaN.
const DEFAULT_NAN_16: u32 = 0x7E00;

/// A rounding mode: those of FPSCR.RMode (DDI 0403E.e A2.5.3), and the one
/// that only instructions of FPv5 select.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Rounding {
    /// To nearest, ties to even.
    Nearest,
    Plus,
    Minus,
    Zero,
    /// To nearest, ties away from zero, only to an integer.
    NearestAway,
}

/// What VCMP and VCMPE find: the flags of DDI 0403E.e table A2-4, as N, Z,
/// C and V in bits 31 to 28.
pub(crate) const EQUAL: u32 = 0x6000_0000;
pub(crate) const LESS: u32 = 0x8000_0000;
pub(crate) const GREATER: u32 = 0x2000_0000;
pub(crate) const UNORDERED: u32 = 0x3000_0000;

/// A destination format: its exponent and fraction bits.
#[derive(Clone, Copy, PartialEq, Eq)]
struct Format {
    exp_bits: u32,
    frac_bits: u32,
}

const SINGLE: Format = Format { exp_bits: 8, frac_bits: 23 };
const HALF: Format = Format { exp_bits: 5, frac_bits: 10 };

/// A value as FPUnpack() finds it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Zero,
    /// `mant` times 2 to the `exp`, `mant` with its top bit at bit 23.
    Finite {
        exp: i32,
        mant: u64,
    },
    Infinity,
    Quiet,
    Signalling,
}

#[derive(Clone, Copy, Debug)]
struct Unpacked {
    sign: bool,
    kind: Kind,
}

impl Unpacked {
    fn is_nan(&self) -> bool {
        matches!(self.kind, Kind::Quiet | Kind::Signalling)
    }

    fn exact(&self) -> Exact {
        match self.kind {
            Kind::Finite { exp, mant } => Exact { sign: self.sign, exp, mant: mant.into() },
            _ => Exact { sign: self.sign, exp: 0, mant: 0 },
        }
    }
}

/// An exact real value, `mant` times 2 to the `exp`, or zero where `mant` is.
#[derive(Clone, Copy, Debug)]
struct Exact {
    sign: bool,
    exp: i32,
    mant: u128,
}

impl Exact {
    fn times(self, other: Exact) -> Exact {
        Exact {
            sign: self.sign != other.sign,
            exp: self.exp + other.exp,
            mant: self.mant * other.mant,
        }
    }

    /// The exact sum of `self` and `other`, of which neither has more than
    /// 113 bits, or a value that rounds as it does.
    fn plus(self, other: Exact) -> Exact {
        if self.mant == 0 {
            return other;
        }
        if other.mant == 0 {
            return self;
        }
        let top = |x: &Exact| x.exp + 127 - x.mant.leading_zeros() as i32;
        let (big, small) = if top(&self) >= top(&other) { (self, other) } else { (other, self) };
        // Move big's top bit to bit 124, which leaves room for the sum.
        let shift = 124 - (127 - big.mant.leading_zeros() as i32);
        let big = Exact { exp: big.exp - shift, mant: big.mant << shift, ..big };
        let below = big.exp - small.exp;
        if below <= 0 {
            return add_aligned(big, Exact { exp: big.exp, mant: small.mant << -below, ..small });
        }
        let kept = if below >= 128 { 0 } else { small.mant >> below };
        if below < 128 && kept << below == small.mant {
            return add_aligned(big, Exact { exp: big.exp, mant: kept, ..small });
        }
        // Bits of small are lost below big's lowest, so the sum lies strictly
        // between two integers at big's exponent. The odd value between them
        // one bit lower rounds as the sum does, as the result has over 100
        // bits and rounding keeps 24.
        let floor = if big.sign == small.sign { big.mant + kept } else { big.mant - kept - 1 };
        Exact { sign: big.sign, exp: big.exp - 1, mant: floor << 1 | 1 }
    }
}

/// The sum of two values with the same exponent.
fn add_aligned(a: Exact, b: Exact) -> Exact {
    if a.sign == b.sign {
        return Exact { mant: a.mant + b.mant, ..a };
    }
    if a.mant >= b.mant {
        Exact { mant: a.mant - b.mant, ..a }
    } else {
        Exact { mant: b.mant - a.mant, ..b }
    }
}

/// Where the part of a value below the last place it keeps lies, in units
/// in the last place.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Error {
    Nothing,
    BelowHalf,
    Half,
    AboveHalf,
}

/// The arithmetic of the FP extension under one value of FPSCR: its
/// controls, and the cumulative flags that operations set.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Fp {
    rounding: Rounding,
    flush: bool,
    default_nan: bool,
    ahp: bool,
    /// The flags the operations set, in FPSCR's bits.
    pub(crate) flags: u32,
}

impl Fp {
    /// The arithmetic as FPSCR's controls select it.
    pub(crate) fn new(fpscr: u32) -> Fp {
        let rounding = match fpscr >> 22 & 3 {
            0 => Rounding::Nearest,
            1 => Rounding::Plus,
            2 => Rounding::Minus,
            _ => Rounding::Zero,
        };
        Fp {
            rounding,
            flush: fpscr & FZ != 0,
            default_nan: fpscr & DN != 0,
            ahp: fpscr & AHP != 0,
            flags: 0,
        }
    }

    /// FPUnpack() of a single-precision value, which flushes a denormal to
    /// zero in flush-to-zero mode and raises Input Denormal for it.
    fn unpack(&mut self, bits: u32) -> Unpacked {
        let sign = bits >> 31 != 0;
        let exp = bits >> 23 & 0xFF;
        let frac = bits & 0x7F_FFFF;
        let kind = match exp {
            0 if frac == 0 => Kind::Zero,
            0 if self.flush => {
                self.flags |= IDC;
                Kind::Zero
            }
            0 => finite(-149, frac.into()),
            0xFF if frac == 0 => Kind::Infinity,
            0xFF if frac & 1 << 22 != 0 => Kind::Quiet,
            0xFF => Kind::Signalling,
            _ => finite(exp as i32 - 150, u64::from(frac | 1 << 23)),
        };
        Unpacked { sign, kind }
    }

    /// FPUnpack() of a half-precision value. Flush-to-zero does not apply,
    /// and with AHP the top exponent is that of normal numbers.
    fn half_unpack(&self, bits: u32) -> Unpacked {
        let sign = bits >> 15 & 1 != 0;
        let exp = bits >> 10 & 0x1F;
        let frac = bits & 0x3FF;
        let kind = match exp {
            0 if frac == 0 => Kind::Zero,
            0 => finite(-24, frac.into()),
            0x1F if !self.ahp && frac == 0 => Kind::Infinity,
            0x1F if !self.ahp && frac & 1 << 9 != 0 => Kind::Quiet,
            0x1F if !self.ahp => Kind::Signalling,
            _ => finite(exp as i32 - 25, u64::from(frac | 1 << 10)),
        };
        Unpacked { sign, kind }
    }

    /// FPProcessNaN(): a signalling NaN is made quiet and raises Invalid
    /// Operation. Default NaN mode replaces any NaN.
    fn process_nan(&mut self, x: Unpacked, bits: u32) -> u32 {
        let mut result = bits;
        if x.kind == Kind::Signalling {
            result |= 1 << 22;
            self.flags |= IOC;
        }
        if self.default_nan { DEFAULT_NAN } else { result }
    }

    /// FPProcessNaNs() and FPProcessNaNs3(): the first signalling NaN, else
    /// the first quiet one, gives the result.
    fn process_nans(&mut self, operands: &[(Unpacked, u32)]) -> Option<u32> {
        let first = |kind| operands.iter().find(|(x, _)| x.kind == kind);
        let (x, bits) = first(Kind::Signalling).or_else(|| first(Kind::Quiet))?;
        Some(self.process_nan(*x, *bits))
    }

    fn invalid(&mut self) -> u32 {
        self.flags |= IOC;
        DEFAULT_NAN
    }

    /// FPRound(): round `value`, which is not zero, to `format`. This is
    /// where Overflow, Underflow and Inexact are raised, and where a tiny
    /// result is flushed to zero.
    fn round(&mut self, value: Exact, format: Format) -> u32 {
        self.round_as(value, format, self.rounding)
    }

    fn round_as(&mut self, value: Exact, format: Format, rounding: Rounding) -> u32 {
        debug_assert!(value.mant != 0);
        let (e, f) = (format.exp_bits as i32, format.frac_bits as i32);
        let sign_bit = u32::from(value.sign) << (e + f);
        // The value is mant times 2 to the exp, in [2^exponent, 2^(exponent
        // + 1)).
        let Exact { mut mant, mut exp, .. } = value;
        let mut sticky = false;
        let top = 127 - mant.leading_zeros() as i32;
        if top > 100 {
            let shift = top - 100;
            sticky = mant & ((1 << shift) - 1) != 0;
            mant >>= shift;
            exp += shift;
        } else {
            mant <<= 100 - top;
            exp -= 100 - top;
        }
        let exponent = exp + 100;
        let minimum_exp = 2 - (1 << (e - 1));

        if self.flush && format == SINGLE && exponent < minimum_exp {
            self.flags |= UFC;
            return sign_bit;
        }

        // Biased so that the minimum exponent is 1, and lower ones 0, for a
        // result that may underflow.
        let mut biased_exp = (exponent - minimum_exp + 1).max(0);
        let last_place = if biased_exp == 0 { minimum_exp - f } else { exponent - f };
        // At least 100 - 23, as the top bit is at 100.
        let shift = last_place - exp;
        let (mut int_mant, mut error) = if shift > 101 {
            // All of the value is below half the last place.
            (0, Error::BelowHalf)
        } else {
            let rest = mant & ((1 << shift) - 1);
            let half = 1 << (shift - 1);
            let error = match rest.cmp(&half) {
                _ if rest == 0 && !sticky => Error::Nothing,
                std::cmp::Ordering::Less => Error::BelowHalf,
                std::cmp::Ordering::Equal if !sticky => Error::Half,
                _ => Error::AboveHalf,
            };
            ((mant >> shift) as u32, error)
        };

        if biased_exp == 0 && error != Error::Nothing {
            self.flags |= UFC;
        }

        let (round_up, overflow_to_inf) = match rounding {
            Rounding::Nearest => {
                (error == Error::AboveHalf || error == Error::Half && int_mant & 1 != 0, true)
            }
            Rounding::Plus => (error != Error::Nothing && !value.sign, !value.sign),
            Rounding::Minus => (error != Error::Nothing && value.sign, value.sign),
            Rounding::Zero => (false, false),
            Rounding::NearestAway => unreachable!("FPSCR does not select it"),
        };
        if round_up {
            int_mant += 1;
            if int_mant == 1 << f {
                // Rounded up from a denormal to a normal number.
                biased_exp = 1;
            }
            if int_mant == 1 << (f + 1) {
                biased_exp += 1;
                int_mant >>= 1;
            }
        }

        let frac = int_mant & ((1 << f) - 1);
        let result = if format == HALF && self.ahp {
            if biased_exp >= 1 << e {
                self.flags |= IOC;
                return sign_bit | 0x7FFF;
            }
            sign_bit | (biased_exp as u32) << f | frac
        } else if biased_exp >= (1 << e) - 1 {
            self.flags |= OFC;
            error = Error::AboveHalf;
            let infinity = sign_bit | ((1 << e) - 1) << f;
            if overflow_to_inf { infinity } else { infinity - 1 }
        } else {
            sign_bit | (biased_exp as u32) << f | frac
        };
        if error != Error::Nothing {
            self.flags |= IXC;
        }
        result
    }

    /// The rounded result of an exact value that may be zero, as FPAdd(),
    /// FPSub() and FPMulAdd() give it: an exact zero is +0, or -0 when
    /// rounding towards minus infinity.
    fn round_sum(&mut self, value: Exact) -> u32 {
        if value.mant == 0 {
            return u32::from(self.rounding == Rounding::Minus) << 31;
        }
        self.round(value, SINGLE)
    }

    /// FPAdd().
    pub(crate) fn add(&mut self, a: u32, b: u32) -> u32 {
        let (x, y) = (self.unpack(a), self.unpack(b));
        if let Some(nan) = self.process_nans(&[(x, a), (y, b)]) {
            return nan;
        }
        match (x.kind, y.kind) {
            (Kind::Infinity, Kind::Infinity) if x.sign != y.sign => self.invalid(),
            (Kind::Infinity, _) => infinity(x.sign),
            (_, Kind::Infinity) => infinity(y.sign),
            (Kind::Zero, Kind::Zero) if x.sign == y.sign => zero(x.sign),
            _ => self.round_sum(x.exact().plus(y.exact())),
        }
    }

    /// FPSub(), which is FPAdd() of the negated second operand but for the
    /// NaN it returns.
    pub(crate) fn sub(&mut self, a: u32, b: u32) -> u32 {
        let (x, y) = (self.unpack(a), self.unpack(b));
        if let Some(nan) = self.process_nans(&[(x, a), (y, b)]) {
            return nan;
        }
        let y = Unpacked { sign: !y.sign, ..y };
        match (x.kind, y.kind) {
            (Kind::Infinity, Kind::Infinity) if x.sign != y.sign => self.invalid(),
            (Kind::Infinity, _) => infinity(x.sign),
            (_, Kind::Infinity) => infinity(y.sign),
            (Kind::Zero, Kind::Zero) if x.sign == y.sign => zero(x.sign),
            _ => self.round_sum(x.exact().plus(y.exact())),
        }
    }

    /// FPMul().
    pub(crate) fn mul(&mut self, a: u32, b: u32) -> u32 {
        let (x, y) = (self.unpack(a), self.unpack(b));
        if let Some(nan) = self.process_nans(&[(x, a), (y, b)]) {
            return nan;
        }
        let sign = x.sign != y.sign;
        match (x.kind, y.kind) {
            (Kind::Infinity, Kind::Zero) | (Kind::Zero, Kind::Infinity) => self.invalid(),
            (Kind::Infinity, _) | (_, Kind::Infinity) => infinity(sign),
            (Kind::Zero, _) | (_, Kind::Zero) => zero(sign),
            _ => self.round(x.exact().times(y.exact()), SINGLE),
        }
    }

    /// FPDiv().
    pub(crate) fn div(&mut self, a: u32, b: u32) -> u32 {
        let (x, y) = (self.unpack(a), self.unpack(b));
        if let Some(nan) = self.process_nans(&[(x, a), (y, b)]) {
            return nan;
        }
        let sign = x.sign != y.sign;
        match (x.kind, y.kind) {
            (Kind::Infinity, Kind::Infinity) | (Kind::Zero, Kind::Zero) => self.invalid(),
            (Kind::Infinity, _) => infinity(sign),
            (_, Kind::Zero) => {
                self.flags |= DZC;
                infinity(sign)
            }
            (Kind::Zero, _) | (_, Kind::Infinity) => zero(sign),
            (Kind::Finite { exp: ea, mant: ma }, Kind::Finite { exp: eb, mant: mb }) => {
                // The quotient to 76 bits or more, and whether anything is
                // left over.
                let dividend = u128::from(ma) << 100;
                let divisor = u128::from(mb);
                let (q, r) = (dividend / divisor, dividend % divisor);
                // A remainder stands for a bit below all of the quotient's.
                let mant = q << 1 | u128::from(r != 0);
                self.round(Exact { sign, exp: ea - 100 - eb - 1, mant }, SINGLE)
            }
            _ => unreachable!("NaNs are handled first"),
        }
    }

    /// FPMulAdd(): `addend` plus `a` times `b`, rounded once.
    pub(crate) fn mul_add(&mut self, addend: u32, a: u32, b: u32) -> u32 {
        let (c, x, y) = (self.unpack(addend), self.unpack(a), self.unpack(b));
        let inf_times_zero =
            matches!((x.kind, y.kind), (Kind::Infinity, Kind::Zero) | (Kind::Zero, Kind::Infinity));
        if let Some(nan) = self.process_nans(&[(c, addend), (x, a), (y, b)]) {
            // A quiet NaN addend does not hide the invalid product.
            if c.kind == Kind::Quiet && inf_times_zero {
                return self.invalid();
            }
            return nan;
        }
        let sign_p = x.sign != y.sign;
        let inf_p = x.kind == Kind::Infinity || y.kind == Kind::Infinity;
        let zero_p = x.kind == Kind::Zero || y.kind == Kind::Zero;
        let inf_c = c.kind == Kind::Infinity;
        if inf_times_zero || inf_c && inf_p && c.sign != sign_p {
            self.invalid()
        } else if inf_c && !c.sign || inf_p && !sign_p {
            infinity(false)
        } else if inf_c || inf_p {
            infinity(true)
        } else if c.kind == Kind::Zero && zero_p && c.sign == sign_p {
            zero(c.sign)
        } else {
            self.round_sum(c.exact().plus(x.exact().times(y.exact())))
        }
    }

    /// FPSqrt().
    pub(crate) fn sqrt(&mut self, a: u32) -> u32 {
        let x = self.unpack(a);
        match x.kind {
            Kind::Quiet | Kind::Signalling => self.process_nan(x, a),
            Kind::Zero => zero(x.sign),
            Kind::Infinity if !x.sign => infinity(false),
            _ if x.sign => self.invalid(),
            Kind::Finite { exp, mant } => {
                // Scale the value to over 120 bits by an even power of two,
                // take the integer root, and keep whether it was exact as a
                // bit below the root's.
                let shift = if (exp - 100) % 2 == 0 { 100 } else { 101 };
                let square = u128::from(mant) << shift;
                let root = isqrt(square);
                let exact = root * root == square;
                let mant = root << 1 | u128::from(!exact);
                self.round(Exact { sign: false, exp: (exp - shift) / 2 - 1, mant }, SINGLE)
            }
            Kind::Infinity => unreachable!("handled above"),
        }
    }

    /// FPCompare(): the flags of table A2-4. A NaN raises Invalid
    /// Operation if it signals, or with `quiet_nan_exc`, as VCMPE has it.
    pub(crate) fn compare(&mut self, a: u32, b: u32, quiet_nan_exc: bool) -> u32 {
        let (x, y) = (self.unpack(a), self.unpack(b));
        if x.is_nan() || y.is_nan() {
            if x.kind == Kind::Signalling || y.kind == Kind::Signalling || quiet_nan_exc {
                self.flags |= IOC;
            }
            return UNORDERED;
        }
        match order(x).cmp(&order(y)) {
            std::cmp::Ordering::Equal => EQUAL,
            std::cmp::Ordering::Less => LESS,
            std::cmp::Ordering::Greater => GREATER,
        }
    }

    /// FPToFixed(): `a` times 2 to the `frac_bits`, rounded to an integer
    /// that `size` bits hold, signed or not. Out of range, the result
    /// saturates and raises Invalid Operation, and so does a NaN, which
    /// gives 0. `round_zero` rounds towards zero, whatever FPSCR selects.
    /// The result is in the low `size` bits.
    pub(crate) fn fp_to_fixed(
        &mut self,
        a: u32,
        size: u32,
        frac_bits: u32,
        unsigned: bool,
        round_zero: bool,
    ) -> u32 {
        let rounding = if round_zero { Rounding::Zero } else { self.rounding };
        self.fp_to_fixed_rounded(a, size, frac_bits, unsigned, rounding)
    }

    /// FPToFixedDirected(): `a` as a 32-bit integer, rounded as `rounding`
    /// says, whatever FPSCR selects.
    pub(crate) fn fp_to_int_directed(&mut self, a: u32, unsigned: bool, rounding: Rounding) -> u32 {
        self.fp_to_fixed_rounded(a, 32, 0, unsigned, rounding)
    }

    fn fp_to_fixed_rounded(
        &mut self,
        a: u32,
        size: u32,
        frac_bits: u32,
        unsigned: bool,
        rounding: Rounding,
    ) -> u32 {
        let x = self.unpack(a);
        let (min, max): (i128, i128) = if unsigned {
            (0, (1 << size) - 1)
        } else {
            (-(1 << (size - 1)), (1 << (size - 1)) - 1)
        };
        let saturate = |value: i128| value.clamp(min, max) as u32 & (((1u64 << size) - 1) as u32);
        let (int_result, inexact) = match x.kind {
            Kind::Quiet | Kind::Signalling => {
                self.flags |= IOC;
                return 0;
            }
            Kind::Zero => return 0,
            Kind::Infinity => {
                self.flags |= IOC;
                return saturate(if x.sign { min } else { max });
            }
            Kind::Finite { exp, mant } => {
                to_integer(x.sign, exp + frac_bits as i32, mant, rounding)
            }
        };
        if int_result < min || int_result > max {
            self.flags |= IOC;
        } else if inexact {
            self.flags |= IXC;
        }
        saturate(int_result)
    }

    /// FPRoundInt(): `a` rounded to an integer, in floating point, as
    /// `rounding` says, or without it as FPSCR selects. Only with `exact` does
    /// a result that is not `a` raise Inexact.
    pub(crate) fn round_int(&mut self, a: u32, rounding: Option<Rounding>, exact: bool) -> u32 {
        let x = self.unpack(a);
        match x.kind {
            Kind::Quiet | Kind::Signalling => self.process_nan(x, a),
            Kind::Infinity => a,
            Kind::Zero => zero(x.sign),
            // An integer already.
            Kind::Finite { exp, .. } if exp >= 0 => a,
            Kind::Finite { exp, mant } => {
                let rounding = rounding.unwrap_or(self.rounding);
                let (integer, inexact) = to_integer(x.sign, exp, mant, rounding);
                if exact && inexact {
                    self.flags |= IXC;
                }
                if integer == 0 {
                    return zero(x.sign);
                }
                self.round(Exact { sign: x.sign, exp: 0, mant: integer.unsigned_abs() }, SINGLE)
            }
        }
    }

    /// FPMaxNum(): the larger of `a` and `b`, +0 being larger than -0. A
    /// quiet NaN gives way to a number.
    pub(crate) fn max_num(&mut self, a: u32, b: u32) -> u32 {
        self.extreme_num(a, b, true)
    }

    /// FPMinNum(): the smaller of `a` and `b`, -0 being smaller than +0. A
    /// quiet NaN gives way to a number.
    pub(crate) fn min_num(&mut self, a: u32, b: u32) -> u32 {
        self.extreme_num(a, b, false)
    }

    fn extreme_num(&mut self, a: u32, b: u32, largest: bool) -> u32 {
        let (x, y) = (self.unpack(a), self.unpack(b));
        // A denormal that was flushed is a zero.
        let value = |x: Unpacked, bits| if x.kind == Kind::Zero { zero(x.sign) } else { bits };
        match (x.kind, y.kind) {
            (Kind::Quiet, _) if !y.is_nan() => return value(y, b),
            (_, Kind::Quiet) if !x.is_nan() => return value(x, a),
            _ => {}
        }
        if let Some(nan) = self.process_nans(&[(x, a), (y, b)]) {
            return nan;
        }
        // Between two zeros the sign decides.
        let key = |x: Unpacked| (order(x), !x.sign);
        if (key(x) > key(y)) == largest { value(x, a) } else { value(y, b) }
    }

    /// FixedToFP(): the low `size` bits of `a`, signed or not, divided by 2
    /// to the `frac_bits`. `round_nearest` rounds to nearest, whatever FPSCR
    /// selects.
    pub(crate) fn fixed_to_fp(
        &mut self,
        a: u32,
        size: u32,
        frac_bits: u32,
        unsigned: bool,
        round_nearest: bool,
    ) -> u32 {
        let rounding = if round_nearest { Rounding::Nearest } else { self.rounding };
        let low = u64::from(a) & ((1 << size) - 1);
        let value =
            if unsigned || low >> (size - 1) == 0 { low as i64 } else { low as i64 - (1 << size) };
        if value == 0 {
            return 0;
        }
        let exact =
            Exact { sign: value < 0, exp: -(frac_bits as i32), mant: value.unsigned_abs().into() };
        self.round_as(exact, SINGLE, rounding)
    }

    /// FPHalfToSingle(): the half-precision value in the low 16 bits of `a`.
    pub(crate) fn half_to_single(&mut self, a: u32) -> u32 {
        let x = self.half_unpack(a);
        match x.kind {
            Kind::Quiet | Kind::Signalling => {
                if x.kind == Kind::Signalling {
                    self.flags |= IOC;
                }
                if self.default_nan {
                    DEFAULT_NAN
                } else {
                    u32::from(x.sign) << 31 | DEFAULT_NAN | (a & 0x1FF) << 13
                }
            }
            Kind::Infinity => infinity(x.sign),
            Kind::Zero => zero(x.sign),
            Kind::Finite { .. } => self.round(x.exact(), SINGLE),
        }
    }

    /// FPSingleToHalf(): `a` in half precision, in the low 16 bits.
    pub(crate) fn single_to_half(&mut self, a: u32) -> u32 {
        let x = self.unpack(a);
        let sign = u32::from(x.sign) << 15;
        match x.kind {
            Kind::Quiet | Kind::Signalling => {
                if x.kind == Kind::Signalling || self.ahp {
                    self.flags |= IOC;
                }
                if self.ahp {
                    sign
                } else if self.default_nan {
                    DEFAULT_NAN_16
                } else {
                    sign | DEFAULT_NAN_16 | (a >> 13 & 0x1FF)
                }
            }
            Kind::Infinity if self.ahp => {
                self.flags |= IOC;
                sign | 0x7FFF
            }
            Kind::Infinity => sign | 0x7C00,
            Kind::Zero => sign,
            Kind::Finite { .. } => self.round(x.exact(), HALF),
        }
    }
}

/// A finite value of `mant` times 2 to the `exp`, normalised so that the
/// top bit of `mant` is bit 23.
fn finite(exp: i32, mant: u64) -> Kind {
    let shift = mant.leading_zeros() as i32 - 40;
    Kind::Finite { exp: exp - shift, mant: mant << shift }
}

/// The value of `mant` times 2 to the `exp`, negative with `sign`, rounded
/// to an integer, and whether that changed it.
fn to_integer(sign: bool, exp: i32, mant: u64, rounding: Rounding) -> (i128, bool) {
    // The magnitude, rounded down, and the error.
    let (magnitude, error): (i128, Error) = if exp >= 0 {
        // 24 bits shifted by 40 are past any 33-bit range.
        (i128::from(mant) << exp.min(40), Error::Nothing)
    } else {
        let shift = (-exp).min(64);
        let mant = u128::from(mant);
        let rest = mant & ((1 << shift) - 1);
        let half = 1 << (shift - 1);
        let error = match rest.cmp(&half) {
            _ if rest == 0 => Error::Nothing,
            std::cmp::Ordering::Less => Error::BelowHalf,
            std::cmp::Ordering::Equal => Error::Half,
            std::cmp::Ordering::Greater => Error::AboveHalf,
        };
        ((mant >> shift) as i128, error)
    };
    // RoundDown() of the signed value, and the error above it.
    let (integer, error) = match (sign, error) {
        (false, _) => (magnitude, error),
        (true, Error::Nothing) => (-magnitude, error),
        (true, Error::BelowHalf) => (-magnitude - 1, Error::AboveHalf),
        (true, Error::AboveHalf) => (-magnitude - 1, Error::BelowHalf),
        (true, Error::Half) => (-magnitude - 1, Error::Half),
    };
    let inexact = error != Error::Nothing;
    let round_up = match rounding {
        Rounding::Nearest => error == Error::AboveHalf || error == Error::Half && integer & 1 != 0,
        Rounding::Plus => inexact,
        Rounding::Minus => false,
        Rounding::Zero => inexact && integer < 0,
        Rounding::NearestAway => error == Error::AboveHalf || error == Error::Half && integer >= 0,
    };
    (integer + i128::from(round_up), inexact)
}

fn zero(sign: bool) -> u32 {
    u32::from(sign) << 31
}

fn infinity(sign: bool) -> u32 {
    zero(sign) | 0x7F80_0000
}

/// FPNeg().
pub(crate) fn neg(a: u32) -> u32 {
    a ^ 1 << 31
}

/// FPAbs().
pub(crate) fn abs(a: u32) -> u32 {
    a & !(1 << 31)
}

/// VFPExpandImm() of a single-precision constant (DDI 0403E.e A6.4.1).
pub(crate) fn expand_imm(imm8: u32) -> u32 {
    let b = imm8 >> 6 & 1;
    let exp = (b ^ 1) << 7 | (if b != 0 { 0x1F } else { 0 }) << 2 | imm8 >> 4 & 3;
    (imm8 >> 7) << 31 | exp << 23 | (imm8 & 0xF) << 19
}

/// A value that is not a NaN as a number that orders as the value does:
/// both zeros are 0.
fn order(x: Unpacked) -> i64 {
    let magnitude = match x.kind {
        Kind::Zero => 0,
        Kind::Finite { exp, mant } => {
            // Normalised, the exponent orders first, then the mantissa.
            i64::from(exp + 200) << 24 | mant as i64
        }
        Kind::Infinity => i64::MAX,
        Kind::Quiet | Kind::Signalling => unreachable!("NaNs do not order"),
    };
    if x.sign { -magnitude } else { magnitude }
}

/// The integer square root of `n`, rounded down.
fn isqrt(n: u128) -> u128 {
    let mut root = 0u128;
    let mut rest = n;
    let mut bit = 1u128 << 126;
    while bit > n {
        bit >>= 2;
    }
    while bit != 0 {
        if rest >= root + bit {
            rest -= root + bit;
            root = (root >> 1) + bit;
        } else {
            root >>= 1;
        }
        bit >>= 2;
    }
    root
}
