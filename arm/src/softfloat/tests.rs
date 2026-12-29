//! Unit tests of the single-precision arithmetic against the pseudocode of
//! DDI 0403E.e A2.5.4, and against the host's IEEE 754 arithmetic where
//! the two agree: round to nearest, no flush-to-zero, and no NaN results.

use super::*;

const ONE: u32 = 0x3F80_0000;
const TWO: u32 = 0x4000_0000;
const MIN_NORMAL: u32 = 0x0080_0000;
const MAX_NORMAL: u32 = 0x7F7F_FFFF;
const INFINITY: u32 = 0x7F80_0000;
const NEG: u32 = 1 << 31;
/// A quiet and a signalling NaN with payloads.
const QNAN: u32 = 0x7FC0_1234;
const SNAN: u32 = 0x7F80_5678;

const RN: u32 = 0;
const RP: u32 = 1 << 22;
const RM: u32 = 2 << 22;
const RZ: u32 = 3 << 22;

/// Run `op` under `fpscr`, and return its result and the flags it set.
fn run(fpscr: u32, op: impl FnOnce(&mut Fp) -> u32) -> (u32, u32) {
    let mut fp = Fp::new(fpscr);
    let result = op(&mut fp);
    (result, fp.flags)
}

/// A value exactly halfway between 1.0 and the next number up rounds to
/// even in Round to Nearest, up only towards plus infinity for a positive
/// one, and towards minus infinity for a negative one.
///
/// DDI 0403E.e A2.5.4, FPRound().
#[test]
fn each_rounding_mode_rounds_a_tie_its_own_way() {
    let half_ulp = 0x3380_0000; // 2^-24
    for (fpscr, positive, negative) in [
        (RN, ONE, ONE | NEG),
        (RP, ONE + 1, ONE | NEG),
        (RM, ONE, (ONE + 1) | NEG),
        (RZ, ONE, ONE | NEG),
    ] {
        assert_eq!(run(fpscr, |fp| fp.add(ONE, half_ulp)), (positive, IXC), "{fpscr:#x}");
        let sum = run(fpscr, |fp| fp.add(ONE | NEG, half_ulp | NEG));
        assert_eq!(sum, (negative, IXC), "{fpscr:#x}");
    }
}

/// Round to Nearest rounds a tie to the even neighbour, which can be up.
///
/// DDI 0403E.e A2.5.4, FPRound().
#[test]
fn round_to_nearest_rounds_a_tie_to_even() {
    let half_ulp = 0x3380_0000;
    assert_eq!(run(RN, |fp| fp.add(ONE + 1, half_ulp)), (ONE + 2, IXC));
}

/// An exact sum of zero is +0, or -0 when rounding towards minus infinity.
/// Zeros of the same sign add to that zero.
///
/// DDI 0403E.e A2.5.4, FPAdd().
#[test]
fn an_exact_zero_sum_takes_its_sign_from_the_rounding_mode() {
    for (fpscr, zero) in [(RN, 0), (RP, 0), (RM, NEG), (RZ, 0)] {
        assert_eq!(run(fpscr, |fp| fp.add(ONE, ONE | NEG)), (zero, 0), "{fpscr:#x}");
        assert_eq!(run(fpscr, |fp| fp.sub(TWO, TWO)), (zero, 0), "{fpscr:#x}");
        assert_eq!(run(fpscr, |fp| fp.add(NEG, NEG)), (NEG, 0), "{fpscr:#x}");
        assert_eq!(run(fpscr, |fp| fp.add(0, 0)), (0, 0), "{fpscr:#x}");
    }
}

/// An overflow raises Overflow and Inexact, and gives an infinity or the
/// largest normal number as table A2-3 gives for the rounding mode.
///
/// DDI 0403E.e A2.5.4, table A2-3.
#[test]
fn an_overflow_gives_infinity_or_the_largest_number_by_rounding_mode() {
    for (fpscr, positive, negative) in [
        (RN, INFINITY, INFINITY | NEG),
        (RP, INFINITY, MAX_NORMAL | NEG),
        (RM, MAX_NORMAL, INFINITY | NEG),
        (RZ, MAX_NORMAL, MAX_NORMAL | NEG),
    ] {
        assert_eq!(run(fpscr, |fp| fp.mul(MAX_NORMAL, TWO)), (positive, OFC | IXC), "{fpscr:#x}");
        let product = run(fpscr, |fp| fp.mul(MAX_NORMAL, TWO | NEG));
        assert_eq!(product, (negative, OFC | IXC), "{fpscr:#x}");
    }
}

/// Underflow is detected before rounding: a product just below the
/// smallest normal number that rounds up to it still raises Underflow.
///
/// DDI 0403E.e A2.5.4, FPRound(), and 100166 0001-04 section 7.2.6,
/// "Underflow".
#[test]
fn tininess_is_detected_before_rounding() {
    // (1 - 2^-24) * 2^-126 is half a denormal step below 2^-126, and rounds
    // to even, which is 2^-126.
    let below_one = 0x3F7F_FFFF;
    assert_eq!(run(RN, |fp| fp.mul(below_one, MIN_NORMAL)), (MIN_NORMAL, UFC | IXC));
}

/// A denormal result that is exact raises no Underflow, and one that is
/// not raises Underflow and Inexact.
///
/// DDI 0403E.e A2.5.4, "Floating-point exceptions", UFC.
#[test]
fn only_an_inexact_denormal_result_underflows() {
    let half = 0x3F00_0000;
    assert_eq!(run(RN, |fp| fp.mul(MIN_NORMAL, half)), (0x0040_0000, 0));
    let third = 0x3EAA_AAAB;
    let (result, flags) = run(RN, |fp| fp.mul(MIN_NORMAL, third));
    assert_eq!((result, flags), (0x002A_AAAB, UFC | IXC));
}

/// In flush-to-zero mode, a denormal input counts as a zero of its sign
/// and raises Input Denormal, but not Inexact.
///
/// DDI 0403E.e A2.5.4, "Flush-to-zero".
#[test]
fn flush_to_zero_treats_a_denormal_input_as_zero() {
    let denormal = 0x0000_0001;
    assert_eq!(run(FZ, |fp| fp.add(ONE, denormal)), (ONE, IDC));
    assert_eq!(run(FZ, |fp| fp.mul(ONE, denormal | NEG)), (NEG, IDC));
    // Infinity times a flushed denormal is infinity times zero.
    assert_eq!(run(FZ, |fp| fp.mul(INFINITY, denormal)), (DEFAULT_NAN, IDC | IOC));
    // A denormal divisor divides by zero.
    assert_eq!(run(FZ, |fp| fp.div(ONE, denormal)), (INFINITY, IDC | DZC));
    // Without flush-to-zero, it is a number.
    assert_eq!(run(RN, |fp| fp.add(ONE, denormal)), (ONE, IXC));
}

/// In flush-to-zero mode, a result below the smallest normal number before
/// rounding is a zero of its sign, and raises Underflow but not Inexact,
/// even where a denormal would hold it exactly.
///
/// DDI 0403E.e A2.5.4, "Flush-to-zero", and FPRound().
#[test]
fn flush_to_zero_flushes_a_tiny_result() {
    let half = 0x3F00_0000;
    assert_eq!(run(FZ, |fp| fp.mul(MIN_NORMAL, half)), (0, UFC));
    assert_eq!(run(FZ, |fp| fp.mul(MIN_NORMAL | NEG, half)), (NEG, UFC));
    // Tiny before rounding, even if it would round to the smallest normal.
    assert_eq!(run(FZ, |fp| fp.mul(0x3F7F_FFFF, MIN_NORMAL)), (0, UFC));
}

/// A signalling NaN raises Invalid Operation and gives itself made quiet,
/// before a quiet NaN of another operand. Of two quiet NaNs, the first
/// gives the result.
///
/// DDI 0403E.e A2.5.4, "NaN handling and the Default NaN", and
/// FPProcessNaNs().
#[test]
fn nans_propagate_by_the_arm_rules() {
    let quiet = SNAN | 1 << 22;
    assert_eq!(run(RN, |fp| fp.add(QNAN, SNAN)), (quiet, IOC));
    assert_eq!(run(RN, |fp| fp.mul(SNAN | NEG, ONE)), (quiet | NEG, IOC));
    assert_eq!(run(RN, |fp| fp.sub(QNAN, QNAN + 1)), (QNAN, 0));
    assert_eq!(run(RN, |fp| fp.div(ONE, QNAN + 1)), (QNAN + 1, 0));
    assert_eq!(run(RN, |fp| fp.sqrt(SNAN)), (quiet, IOC));
    // FPProcessNaNs3() takes the addend first.
    assert_eq!(run(RN, |fp| fp.mul_add(QNAN, SNAN, ONE)), (quiet, IOC));
    assert_eq!(run(RN, |fp| fp.mul_add(QNAN, QNAN + 1, ONE)), (QNAN, 0));
}

/// In Default NaN mode, every NaN result is the default NaN. A signalling
/// NaN still raises Invalid Operation.
///
/// DDI 0403E.e A2.5.4, "NaN handling and the Default NaN".
#[test]
fn default_nan_mode_replaces_every_nan() {
    assert_eq!(run(DN, |fp| fp.add(QNAN, ONE)), (DEFAULT_NAN, 0));
    assert_eq!(run(DN, |fp| fp.mul(ONE, SNAN)), (DEFAULT_NAN, IOC));
    assert_eq!(run(DN, |fp| fp.sqrt(QNAN | NEG)), (DEFAULT_NAN, 0));
    assert_eq!(run(DN, |fp| fp.half_to_single(0x7E01)), (DEFAULT_NAN, 0));
    assert_eq!(run(DN, |fp| fp.single_to_half(QNAN)), (0x7E00, 0));
}

/// Operations without a mathematical value raise Invalid Operation and
/// give the default NaN.
///
/// DDI 0403E.e A2.5.4, FPAdd(), FPSub(), FPMul(), FPDiv() and FPSqrt().
#[test]
fn invalid_operations_give_the_default_nan() {
    let invalid = (DEFAULT_NAN, IOC);
    assert_eq!(run(RN, |fp| fp.add(INFINITY, INFINITY | NEG)), invalid);
    assert_eq!(run(RN, |fp| fp.sub(INFINITY, INFINITY)), invalid);
    assert_eq!(run(RN, |fp| fp.mul(0, INFINITY | NEG)), invalid);
    assert_eq!(run(RN, |fp| fp.div(NEG, 0)), invalid);
    assert_eq!(run(RN, |fp| fp.div(INFINITY, INFINITY)), invalid);
    assert_eq!(run(RN, |fp| fp.sqrt(ONE | NEG)), invalid);
    assert_eq!(run(RN, |fp| fp.sqrt(INFINITY | NEG)), invalid);
    // The square root of -0 is -0.
    assert_eq!(run(RN, |fp| fp.sqrt(NEG)), (NEG, 0));
}

/// A finite dividend that is not zero, divided by zero, gives an infinity
/// and raises Division by Zero. An infinite dividend does not raise it.
///
/// DDI 0403E.e A2.5.4, FPDiv().
#[test]
fn division_by_zero_gives_an_infinity() {
    assert_eq!(run(RN, |fp| fp.div(ONE | NEG, 0)), (INFINITY | NEG, DZC));
    assert_eq!(run(RN, |fp| fp.div(ONE, NEG)), (INFINITY | NEG, DZC));
    assert_eq!(run(RN, |fp| fp.div(INFINITY, 0)), (INFINITY, 0));
    assert_eq!(run(RN, |fp| fp.div(0, INFINITY | NEG)), (NEG, 0));
}

/// The fused multiply-add rounds once: (1 + 2^-12)^2 - (1 + 2^-11) is
/// 2^-24, where rounding the product first gives 0.
///
/// DDI 0403E.e A2.5.4, FPMulAdd().
#[test]
fn the_fused_multiply_add_rounds_once() {
    let a = 0x3F80_0800;
    let c = 0x3F80_1000 | NEG;
    assert_eq!(run(RN, |fp| fp.mul_add(c, a, a)), (0x3380_0000, 0));
    let mut fp = Fp::new(RN);
    let product = fp.mul(a, a);
    assert_eq!(fp.add(c, product), 0);
}

/// Infinity times zero is invalid in a fused multiply-add even where the
/// addend is a quiet NaN.
///
/// DDI 0403E.e A2.5.4, FPMulAdd().
#[test]
fn infinity_times_zero_is_invalid_even_with_a_quiet_nan_addend() {
    assert_eq!(run(RN, |fp| fp.mul_add(QNAN, INFINITY, 0)), (DEFAULT_NAN, IOC));
    assert_eq!(run(RN, |fp| fp.mul_add(ONE, 0, INFINITY)), (DEFAULT_NAN, IOC));
    // An infinite addend of the other sign from an infinite product.
    let sum = run(RN, |fp| fp.mul_add(INFINITY | NEG, INFINITY, ONE));
    assert_eq!(sum, (DEFAULT_NAN, IOC));
    // Zeros of the same sign add exactly.
    assert_eq!(run(RM, |fp| fp.mul_add(NEG, ONE, NEG)), (NEG, 0));
    assert_eq!(run(RN, |fp| fp.mul_add(NEG, ONE, 0)), (0, 0));
}

/// The comparison flags are those of table A2-4. Zeros are equal whatever
/// their signs. A NaN is unordered, and raises Invalid Operation if it
/// signals, or for VCMPE whatever it is.
///
/// DDI 0403E.e A2.5.4, FPCompare() and table A2-4.
#[test]
fn comparisons_give_the_flags_of_table_a2_4() {
    assert_eq!(run(RN, |fp| fp.compare(ONE, ONE, false)), (EQUAL, 0));
    assert_eq!(run(RN, |fp| fp.compare(0, NEG, false)), (EQUAL, 0));
    assert_eq!(run(RN, |fp| fp.compare(ONE | NEG, 0, false)), (LESS, 0));
    assert_eq!(run(RN, |fp| fp.compare(TWO, ONE, false)), (GREATER, 0));
    assert_eq!(run(RN, |fp| fp.compare(INFINITY | NEG, MAX_NORMAL | NEG, false)), (LESS, 0));
    assert_eq!(run(RN, |fp| fp.compare(1, 0, false)), (GREATER, 0));
    assert_eq!(run(RN, |fp| fp.compare(QNAN, ONE, false)), (UNORDERED, 0));
    assert_eq!(run(RN, |fp| fp.compare(ONE, SNAN, false)), (UNORDERED, IOC));
    assert_eq!(run(RN, |fp| fp.compare(ONE, QNAN, true)), (UNORDERED, IOC));
    // A flushed denormal equals zero.
    assert_eq!(run(FZ, |fp| fp.compare(1, NEG, false)), (EQUAL, IDC));
}

/// A conversion to an integer rounds towards zero, or as FPSCR selects.
/// Out of range, it saturates and raises Invalid Operation without
/// Inexact. A NaN gives 0 and raises Invalid Operation.
///
/// DDI 0403E.e A2.5.4, FPToFixed().
#[test]
fn conversions_to_integers_round_and_saturate() {
    let two_and_a_half = 0x4020_0000;
    let to_s32 =
        |fpscr, a, round_zero| run(fpscr, |fp| fp.fp_to_fixed(a, 32, 0, false, round_zero));
    let to_u32 = |fpscr, a, round_zero| run(fpscr, |fp| fp.fp_to_fixed(a, 32, 0, true, round_zero));
    assert_eq!(to_s32(RN, two_and_a_half, true), (2, IXC));
    assert_eq!(to_s32(RN, two_and_a_half, false), (2, IXC));
    assert_eq!(to_s32(RP, two_and_a_half, false), (3, IXC));
    assert_eq!(to_s32(RN, two_and_a_half | NEG, true), (-2i32 as u32, IXC));
    assert_eq!(to_s32(RM, two_and_a_half | NEG, false), (-3i32 as u32, IXC));
    assert_eq!(to_s32(RN, 0x3FC0_0000 | NEG, false), (-2i32 as u32, IXC));
    assert_eq!(to_s32(RN, 0x4F00_0000, true), (i32::MAX as u32, IOC));
    assert_eq!(to_s32(RN, 0x4F00_0000 | NEG, true), (i32::MIN as u32, 0));
    assert_eq!(to_s32(RN, INFINITY | NEG, true), (i32::MIN as u32, IOC));
    assert_eq!(to_s32(RN, QNAN, true), (0, IOC));
    assert_eq!(to_u32(RN, ONE | NEG, true), (0, IOC));
    assert_eq!(to_u32(RN, 0x3F00_0000 | NEG, true), (0, IXC));
    assert_eq!(to_u32(RN, 0x4F80_0000, true), (u32::MAX, IOC));
    assert_eq!(to_u32(RN, 0x4F7F_FFFF, true), (0xFFFF_FF00, 0));
}

/// A conversion to fixed point scales by the fraction bits first, and
/// gives the result in the low bits of the size.
///
/// DDI 0403E.e A2.5.4, FPToFixed(), and A7.7.229.
#[test]
fn conversions_to_fixed_point_scale_by_the_fraction_bits() {
    let one_and_a_quarter = 0x3FA0_0000;
    let (result, flags) = run(RN, |fp| fp.fp_to_fixed(one_and_a_quarter, 16, 8, false, true));
    assert_eq!((result, flags), (0x0140, 0));
    let (result, flags) = run(RN, |fp| fp.fp_to_fixed(ONE | NEG, 16, 8, false, true));
    assert_eq!((result, flags), (0xFF00, 0));
    let (result, flags) = run(RN, |fp| fp.fp_to_fixed(0x4300_0000, 16, 8, false, true));
    assert_eq!((result, flags), (0x7FFF, IOC));
    let (result, flags) = run(RN, |fp| fp.fp_to_fixed(ONE, 32, 32, true, true));
    assert_eq!((result, flags), (u32::MAX, IOC));
}

/// A conversion from an integer or fixed point rounds as FPSCR selects, or
/// to nearest for fixed point.
///
/// DDI 0403E.e A2.5.4, FixedToFP().
#[test]
fn conversions_from_integers_and_fixed_point_round() {
    let big = (1 << 24) + 1;
    assert_eq!(run(RN, |fp| fp.fixed_to_fp(big, 32, 0, false, false)), (0x4B80_0000, IXC));
    assert_eq!(run(RP, |fp| fp.fixed_to_fp(big, 32, 0, false, false)), (0x4B80_0001, IXC));
    assert_eq!(run(RP, |fp| fp.fixed_to_fp(big, 32, 0, false, true)), (0x4B80_0000, IXC));
    assert_eq!(run(RN, |fp| fp.fixed_to_fp(u32::MAX, 32, 0, false, false)), (ONE | NEG, 0));
    assert_eq!(run(RN, |fp| fp.fixed_to_fp(u32::MAX, 32, 0, true, false)), (0x4F80_0000, IXC));
    assert_eq!(run(RN, |fp| fp.fixed_to_fp(0, 32, 0, false, false)), (0, 0));
    // The low 16 bits of 0x1_FF00, signed, with 8 fraction bits, are -1.
    assert_eq!(run(RN, |fp| fp.fixed_to_fp(0x1_FF00, 16, 8, false, true)), (ONE | NEG, 0));
    assert_eq!(run(RN, |fp| fp.fixed_to_fp(0x1_FF00, 16, 8, true, true)), (0x437F_0000, 0));
}

/// Half precision converts to single precision exactly, denormals and
/// NaNs with their payloads included.
///
/// DDI 0403E.e A2.5.4, FPHalfToSingle().
#[test]
fn half_precision_converts_to_single_precision_exactly() {
    assert_eq!(run(RN, |fp| fp.half_to_single(0x3C00)), (ONE, 0));
    assert_eq!(run(RN, |fp| fp.half_to_single(0x8001)), (0xB380_0000, 0));
    assert_eq!(run(RN, |fp| fp.half_to_single(0xFC00)), (INFINITY | NEG, 0));
    assert_eq!(run(RN, |fp| fp.half_to_single(0x7E01)), (0x7FC0_2000, 0));
    assert_eq!(run(RN, |fp| fp.half_to_single(0x7C01)), (0x7FC0_2000, IOC));
    // Flush-to-zero does not apply to half precision.
    assert_eq!(run(FZ, |fp| fp.half_to_single(0x0001)), (0x3380_0000, 0));
}

/// Single precision rounds to half precision, with its overflow and
/// underflow, and NaNs keep the top of their payloads.
///
/// DDI 0403E.e A2.5.4, FPSingleToHalf().
#[test]
fn single_precision_rounds_to_half_precision() {
    assert_eq!(run(RN, |fp| fp.single_to_half(ONE)), (0x3C00, 0));
    assert_eq!(run(RN, |fp| fp.single_to_half(0x3F80_1000)), (0x3C00, IXC));
    assert_eq!(run(RN, |fp| fp.single_to_half(0x4780_0000)), (0x7C00, OFC | IXC));
    assert_eq!(run(RZ, |fp| fp.single_to_half(0x4780_0000)), (0x7BFF, OFC | IXC));
    assert_eq!(run(RN, |fp| fp.single_to_half(0x3380_0000)), (0x0001, 0));
    assert_eq!(run(RN, |fp| fp.single_to_half(0x3300_0001)), (0x0001, UFC | IXC));
    assert_eq!(run(RN, |fp| fp.single_to_half(QNAN | NEG)), (0xFE00, 0));
    assert_eq!(run(RN, |fp| fp.single_to_half(0x7F80_2000)), (0x7E01, IOC));
    // Flush-to-zero flushes the single-precision input, not the result.
    assert_eq!(run(FZ, |fp| fp.single_to_half(1)), (0, IDC));
    assert_eq!(run(FZ, |fp| fp.single_to_half(0x3380_0000)), (0x0001, 0));
}

/// With AHP, the top exponent of half precision holds numbers up to
/// 131008. Larger ones, infinities and NaNs raise Invalid Operation, and
/// NaNs give zero.
///
/// DDI 0403E.e A2.5.4, "Floating-point half-precision formats",
/// FPSingleToHalf() and FPHalfToSingle().
#[test]
fn the_alternative_half_precision_format_has_no_infinities_or_nans() {
    assert_eq!(run(AHP, |fp| fp.half_to_single(0x7C00)), (0x4780_0000, 0));
    assert_eq!(run(AHP, |fp| fp.half_to_single(0xFFFF)), (0xC7FF_E000, 0));
    assert_eq!(run(AHP, |fp| fp.single_to_half(0x4780_0000)), (0x7C00, 0));
    assert_eq!(run(AHP, |fp| fp.single_to_half(0x4800_0000)), (0x7FFF, IOC));
    assert_eq!(run(AHP, |fp| fp.single_to_half(INFINITY | NEG)), (0xFFFF, IOC));
    assert_eq!(run(AHP, |fp| fp.single_to_half(QNAN | NEG)), (0x8000, IOC));
}

/// VFPExpandImm() gives the constants of table A6-6.
///
/// DDI 0403E.e A6.4.1 and table A6-6.
#[test]
fn modified_immediates_expand_to_their_constants() {
    assert_eq!(expand_imm(0x70), ONE);
    assert_eq!(expand_imm(0x00), TWO);
    assert_eq!(expand_imm(0x60), 0x3F00_0000);
    assert_eq!(expand_imm(0xF0), ONE | NEG);
    assert_eq!(expand_imm(0x7F), 0x3FF8_0000);
    assert_eq!(expand_imm(0x3F), 0x41F8_0000);
}

/// A generator of single-precision values that reach every exponent and
/// both ends of the mantissa often.
struct Values(u64);

impl Values {
    fn next(&mut self) -> u32 {
        // xorshift64*.
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 32) as u32
    }

    fn value(&mut self) -> u32 {
        let bits = self.next();
        let sign = bits & NEG;
        let exp = match bits & 7 {
            0 => 0,
            1 => 0xFE + (self.next() & 1),
            2 => self.next() % 8,
            3 => 0xF6 + self.next() % 8,
            _ => self.next() % 0xFF,
        };
        let frac = match bits >> 3 & 3 {
            0 => self.next() & 0xFF,
            1 => 0x7F_FFFF - (self.next() & 0xFF),
            _ => self.next() & 0x7F_FFFF,
        };
        sign | exp << 23 | frac
    }

    /// A value close to `x` in magnitude, often enough to cancel.
    fn near(&mut self, x: u32) -> u32 {
        let delta = self.next() & 0x3FF;
        let sign = self.next() & NEG;
        (x & !NEG).saturating_sub(0x200).saturating_add(delta).min(MAX_NORMAL) | sign
    }
}

/// Where the host's IEEE 754 arithmetic gives the same as the FP extension,
/// in Round to Nearest without flush-to-zero, check against it. NaNs only
/// have to be NaNs, as the host's choose their payloads otherwise.
fn check_against_host(name: &str, ours: u32, host: f32, inputs: &[u32]) {
    if host.is_nan() {
        assert!(f32::from_bits(ours).is_nan(), "{name}{inputs:08x?}: {ours:08x}, host NaN");
    } else {
        assert_eq!(ours, host.to_bits(), "{name}{inputs:08x?}: {ours:08x}, host {host:e}");
    }
}

/// Addition, subtraction, multiplication, division, square root and the
/// fused multiply-add are IEEE 754's, correctly rounded, in Round to
/// Nearest without flush-to-zero.
///
/// DDI 0403E.e A2.5.4, "Floating-point data types and arithmetic", and
/// 100166 0001-04 section 7.2.4.
#[test]
fn arithmetic_rounds_as_ieee_754_does() {
    let mut values = Values(0x1234_5678_9ABC_DEF1);
    let f = f32::from_bits;
    for _ in 0..200_000 {
        let (a, b, c) = (values.value(), values.value(), values.value());
        let b = if values.next() & 1 == 0 { values.near(a) } else { b };
        let mut fp = Fp::new(RN);
        check_against_host("add", fp.add(a, b), f(a) + f(b), &[a, b]);
        check_against_host("sub", fp.sub(a, b), f(a) - f(b), &[a, b]);
        check_against_host("mul", fp.mul(a, b), f(a) * f(b), &[a, b]);
        check_against_host("div", fp.div(a, b), f(a) / f(b), &[a, b]);
        check_against_host("sqrt", fp.sqrt(a), f(a).sqrt(), &[a]);
        let c = if values.next() & 1 == 0 { fp.mul(a, b) ^ NEG } else { c };
        let c = if values.next() & 3 == 0 { values.near(c) } else { c };
        check_against_host("mul_add", fp.mul_add(c, a, b), f(a).mul_add(f(b), f(c)), &[c, a, b]);
        let compare = match f(a).partial_cmp(&f(b)) {
            None => UNORDERED,
            Some(std::cmp::Ordering::Less) => LESS,
            Some(std::cmp::Ordering::Equal) => EQUAL,
            Some(std::cmp::Ordering::Greater) => GREATER,
        };
        assert_eq!(fp.compare(a, b, false), compare, "compare {a:08x} {b:08x}");
        // Rust's conversions round towards zero and saturate, and give 0
        // for a NaN, as VCVT does.
        assert_eq!(fp.fp_to_fixed(a, 32, 0, false, true), f(a) as i32 as u32, "s32 {a:08x}");
        assert_eq!(fp.fp_to_fixed(a, 32, 0, true, true), f(a) as u32, "u32 {a:08x}");
        let int = values.next();
        check_against_host(
            "s32",
            fp.fixed_to_fp(int, 32, 0, false, false),
            int as i32 as f32,
            &[int],
        );
        check_against_host("u32", fp.fixed_to_fp(int, 32, 0, true, false), int as f32, &[int]);
    }
}

/// The flags agree with the result: Inexact exactly where the result is
/// not the exact value, which `f64` holds for a product, and Underflow
/// where it is also tiny before rounding.
///
/// DDI 0403E.e A2.5.4, "Floating-point exceptions".
#[test]
fn inexact_and_underflow_follow_the_exact_product() {
    let mut values = Values(0x0FED_CBA9_8765_4321);
    let f = f32::from_bits;
    for _ in 0..100_000 {
        let (a, b) = (values.value(), values.value());
        let (exact, tiny) = (f64::from(f(a)) * f64::from(f(b)), 2f64.powi(-126));
        if !exact.is_finite() || exact.abs() > f64::from(f32::MAX) {
            continue;
        }
        let (result, flags) = run(RN, |fp| fp.mul(a, b));
        let inexact = f64::from(f(result)) != exact;
        assert_eq!(flags & IXC != 0, inexact, "{a:08x} * {b:08x}: {flags:#x}");
        let underflow = inexact && exact != 0.0 && exact.abs() < tiny;
        assert_eq!(flags & UFC != 0, underflow, "{a:08x} * {b:08x}: {flags:#x}");
    }
}

/// The rounding modes that instructions of FPv5 name, and the integer that
/// each rounds to.
type Directed = (Rounding, fn(f32) -> f32);
const DIRECTED: [Directed; 5] = [
    (Rounding::NearestAway, f32::round),
    (Rounding::Nearest, f32::round_ties_even),
    (Rounding::Plus, f32::ceil),
    (Rounding::Minus, f32::floor),
    (Rounding::Zero, f32::trunc),
];

/// The value of `a` for FPRoundInt() and FPToFixedDirected(): half of the
/// values are small and near a tie, where the modes differ.
fn near_an_integer(values: &mut Values) -> u32 {
    if values.next() & 1 == 0 {
        return values.value();
    }
    let quarters = (values.next() % 65) as f32 / 4.0 - 8.0;
    values.near(quarters.to_bits())
}

/// DDI 0553B.z section E2.1.171, FPRoundInt(): each mode rounds as the
/// host does. The result keeps the sign when it is zero, and Inexact is raised
/// only with `exact`, for a result that is not the operand.
#[test]
fn round_int_rounds_as_each_mode_says() {
    let mut values = Values(0x0BAD_CAFE_1234_5679);
    for _ in 0..100_000 {
        let a = near_an_integer(&mut values);
        let x = f32::from_bits(a);
        for (rounding, host) in DIRECTED {
            let (result, flags) = run(RN, |fp| fp.round_int(a, Some(rounding), true));
            check_against_host("round_int", result, host(x), &[a]);
            if !x.is_nan() {
                assert_eq!(result >> 31, a >> 31, "{rounding:?} {a:08x}");
                assert_eq!(flags, if host(x) == x { 0 } else { IXC }, "{rounding:?} {a:08x}");
                let quiet = run(RN, |fp| fp.round_int(a, Some(rounding), false));
                assert_eq!(quiet, (result, 0));
            }
        }
        for (fpscr, (_, host)) in [RN, RP, RM, RZ].into_iter().zip(&DIRECTED[1..]) {
            let (result, _) = run(fpscr, |fp| fp.round_int(a, None, false));
            check_against_host("round_int", result, host(x), &[a]);
        }
    }
}

/// DDI 0553B.z sections E2.1.165 and E2.1.171: "a NaN is propagated as for
/// normal arithmetic", and a denormal is flushed to zero as FPSCR selects.
#[test]
fn round_int_takes_nans_and_denormals_as_arithmetic_does() {
    let round = |fpscr, a| run(fpscr, |fp| fp.round_int(a, Some(Rounding::Plus), true));
    assert_eq!(round(0, 0x7F80_0001), (0x7FC0_0001, IOC));
    assert_eq!(round(0, 0xFFC0_0001), (0xFFC0_0001, 0));
    assert_eq!(round(DN, 0xFFC0_0001), (DEFAULT_NAN, 0));
    assert_eq!(round(0, 1), (0x3F80_0000, IXC));
    assert_eq!(round(FZ, 1), (0, IDC));
    assert_eq!(round(FZ, NEG | 1), (NEG, IDC));
}

/// DDI 0553B.z section E2.1.177, FPToFixedDirected(): each mode rounds as
/// the host does. A result out of range saturates and raises Invalid Operation,
/// and so does a NaN, which gives 0. Otherwise a rounded one raises Inexact.
#[test]
fn conversions_to_integers_round_as_the_instruction_says() {
    let mut values = Values(0x5EED_0000_1234_5677);
    for _ in 0..100_000 {
        let a = near_an_integer(&mut values);
        let x = f32::from_bits(a);
        for (rounding, host) in DIRECTED {
            // The host's conversions saturate, and give 0 for a NaN.
            let integer = host(x);
            let (signed, unsigned) = (integer as i32 as u32, integer as u32);
            let flags = |fits: bool| match (fits, integer == x) {
                (false, _) => IOC,
                (true, exact) => {
                    if exact {
                        0
                    } else {
                        IXC
                    }
                }
            };
            let fits = (-2147483648.0..2147483648.0).contains(&integer);
            let result = run(RN, |fp| fp.fp_to_int_directed(a, false, rounding));
            assert_eq!(result, (signed, flags(fits)), "s32 {rounding:?} {a:08x}");
            let fits = (0.0..4294967296.0).contains(&integer);
            let result = run(RN, |fp| fp.fp_to_int_directed(a, true, rounding));
            assert_eq!(result, (unsigned, flags(fits)), "u32 {rounding:?} {a:08x}");
        }
    }
}

/// DDI 0553B.z sections E2.1.156 to E2.1.160, FPMaxNum() and FPMinNum(): "Treat
/// a single quiet-NaN as -Infinity", or for the minimum as +Infinity. A
/// signalling NaN, or two quiet ones, propagate. Of two zeros the maximum is
/// the one with the "most positive sign".
#[test]
fn max_num_and_min_num_prefer_a_number_to_a_quiet_nan() {
    const ONE: u32 = 0x3F80_0000;
    const INF: u32 = 0x7F80_0000;
    const QNAN: u32 = 0x7FC0_0001;
    const SNAN: u32 = 0x7F80_0001;
    // a, b, FPSCR, the maximum, the minimum, and the flags of both.
    let cases = [
        (ONE, NEG | ONE, 0, ONE, NEG | ONE, 0),
        (NEG | INF, INF, 0, INF, NEG | INF, 0),
        (0, NEG, 0, 0, NEG, 0),
        (NEG, NEG, 0, NEG, NEG, 0),
        (0, 0, 0, 0, 0, 0),
        (QNAN, ONE, 0, ONE, ONE, 0),
        (QNAN, NEG | INF, 0, NEG | INF, NEG | INF, 0),
        (QNAN, NEG, DN, NEG, NEG, 0),
        (QNAN, 0xFFC0_0002, 0, QNAN, QNAN, 0),
        (QNAN, 0xFFC0_0002, DN, DEFAULT_NAN, DEFAULT_NAN, 0),
        (SNAN, ONE, 0, QNAN, QNAN, IOC),
        (QNAN, SNAN | 2, 0, QNAN | 2, QNAN | 2, IOC),
        (1, 2, 0, 2, 1, 0),
        (NEG | 1, 2, FZ, 0, NEG, IDC),
        (QNAN, NEG | 1, FZ, NEG, NEG, IDC),
        (ONE, 1, FZ, ONE, 0, IDC),
    ];
    for (a, b, fpscr, max, min, flags) in cases {
        let case = format!("{a:08x} {b:08x} with {fpscr:08x}");
        assert_eq!(run(fpscr, |fp| fp.max_num(a, b)), (max, flags), "maximum of {case}");
        assert_eq!(run(fpscr, |fp| fp.min_num(a, b)), (min, flags), "minimum of {case}");
        // Two quiet NaNs give the first, all else goes either way round.
        if max != QNAN || flags != 0 {
            assert_eq!(run(fpscr, |fp| fp.max_num(b, a)), (max, flags), "maximum of {case}");
            assert_eq!(run(fpscr, |fp| fp.min_num(b, a)), (min, flags), "minimum of {case}");
        }
    }
}
