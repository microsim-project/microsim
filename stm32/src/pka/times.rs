//! How many cycles of HCLK the operations of the PKA take: RM0456 rev 7 section
//! 53.5.2.
//!
//! The tables have averages for some lengths. Between those the model takes a
//! straight line, and below them the square of the length. The times for the
//! arithmetic without a curve, which the manual does not have, are stand-ins.
// TODO: measure on hardware: the operations without a time in the manual, and
// how much the time of a curve's depends on the numbers.

/// Times by the length in bits.
type Table = &'static [(u64, u64)];

/// Table 529.
const MONTGOMERY: Table = &[
    (192, 8_600),
    (256, 8_710),
    (320, 11_870),
    (512, 17_000),
    (1024, 102_000),
    (2048, 410_000),
    (3072, 506_000),
    (4096, 822_000),
];
/// A multiplication and what comes on top of those in the exponentiation of
/// table 521: the exponents 3, 17 and 2^16 + 1 take 2, 5 and 17 of them in fast
/// mode.
const MULTIPLICATION: Table = &[(1024, 3_700), (2048, 13_500), (3072, 29_500), (4096, 51_600)];
const EXPONENTIATION: Table = &[(1024, 15_300), (2048, 55_000), (3072, 119_000), (4096, 207_800)];
/// Table 521, with an exponent as long as the modulus.
const PROTECTED: Table =
    &[(1024, 9_958_000), (2048, 63_886_000), (3072, 199_403_000), (4096, 454_318_000)];
const CRT: Table = &[(1024, 1_775_000), (2048, 11_670_000), (3072, 36_886_000), (4096, 84_577_000)];
/// Table 522.
const SCALAR: Table = &[
    (192, 1_590_000),
    (256, 3_083_000),
    (320, 5_339_000),
    (384, 8_518_000),
    (512, 17_818_000),
    (521, 21_053_000),
    (640, 31_826_000),
];
/// Table 523.
const SIGN: Table = &[
    (192, 1_500_000),
    (256, 2_744_000),
    (320, 4_579_000),
    (384, 7_184_000),
    (512, 14_455_000),
    (521, 16_685_000),
    (640, 24_965_000),
];
/// Table 524.
const VERIFY: Table = &[
    (160, 1_011_000),
    (192, 1_495_000),
    (256, 2_938_000),
    (320, 5_014_000),
    (384, 7_979_000),
    (512, 16_804_000),
    (521, 19_254_000),
    (640, 29_582_000),
];
/// Table 525.
const LADDER: Table = &[
    (160, 967_000),
    (192, 1_419_000),
    (256, 2_768_000),
    (320, 4_784_000),
    (384, 7_547_000),
    (512, 15_854_000),
    (521, 18_257_000),
    (640, 28_257_000),
];
/// Table 526.
const TO_AFFINE: Table = &[
    (160, 47_600),
    (192, 78_000),
    (256, 148_300),
    (320, 253_000),
    (384, 419_000),
    (512, 838_400),
    (640, 1_049_300),
];
/// Table 527.
const COMPLETE_ADDITION: Table = &[
    (160, 10_000),
    (192, 12_000),
    (256, 18_000),
    (320, 26_000),
    (384, 39_000),
    (512, 63_000),
    (640, 89_000),
];
/// Table 528.
const POINT_CHECK: Table =
    &[(160, 3_400), (192, 4_200), (256, 6_100), (320, 8_300), (384, 10_900), (512, 17_200)];

fn cycles(table: Table, bits: u32) -> u64 {
    let bits = u64::from(bits);
    let (first, time) = table[0];
    if bits < first {
        return time * bits * bits / (first * first);
    }
    let next = table.partition_point(|&(length, _)| length < bits).clamp(1, table.len() - 1);
    let [(below, low), (above, high)] = [table[next - 1], table[next]];
    low + (high - low) * (bits - below) / (above - below)
}

pub fn montgomery_parameter(bits: u32) -> u64 {
    cycles(MONTGOMERY, bits)
}

/// An exponentiation with the Montgomery parameter: a square for each bit of
/// the exponent after the first, and a multiplication for each other 1.
pub fn exponentiation(bits: u32, exponent_bits: u32, ones: u64) -> u64 {
    let multiplications = u64::from(exponent_bits - 1) + ones.saturating_sub(1);
    cycles(EXPONENTIATION, bits) + multiplications * multiplication(bits)
}

/// In proportion to the length of the exponent, as its bits are not to show.
pub fn protected_exponentiation(bits: u32, exponent_bits: u32) -> u64 {
    cycles(PROTECTED, bits) * u64::from(exponent_bits) / u64::from(bits)
}

pub fn crt(bits: u32) -> u64 {
    cycles(CRT, bits)
}

/// A multiplication, and a stand-in for a reduction.
pub fn multiplication(bits: u32) -> u64 {
    cycles(MULTIPLICATION, bits)
}

/// A stand-in for what goes through the words once.
pub fn addition(bits: u32) -> u64 {
    20 + 8 * u64::from(bits.div_ceil(64))
}

pub fn scalar_multiplication(bits: u32) -> u64 {
    cycles(SCALAR, bits)
}

pub fn sign(bits: u32) -> u64 {
    cycles(SIGN, bits)
}

pub fn verify(bits: u32) -> u64 {
    cycles(VERIFY, bits)
}

pub fn ladder(bits: u32) -> u64 {
    cycles(LADDER, bits)
}

/// The conversion of a point, most of which is an inversion, and a stand-in for
/// that alone.
pub fn to_affine(bits: u32) -> u64 {
    cycles(TO_AFFINE, bits)
}

pub fn complete_addition(bits: u32) -> u64 {
    cycles(COMPLETE_ADDITION, bits)
}

pub fn point_check(bits: u32) -> u64 {
    cycles(POINT_CHECK, bits)
}
