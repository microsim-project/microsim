//! Unit tests of the DSP extension: parallel addition and subtraction,
//! saturating arithmetic, packing, the extends that add, SEL, USAD8, the
//! multiplies, and the GE bits of APSR.
//!
//! Encodings are from the tables of DDI 0403E.e A5.3, and each instruction
//! takes one cycle (100166 0001-04 table 3-2).

use super::*;
use crate::v7m::Config;

/// The GE bits of APSR.
const GE: u32 = 0xF << 16;
const Q: u32 = 1 << 27;

/// What a 32-bit instruction gives with Rn r1 = `n`, Rm r2 = `m`, Ra r3 =
/// `a` and APSR `apsr`: Rd r0, APSR, and its cycles.
fn run_one(instruction: [u16; 2], [n, m, a]: [u32; 3], apsr: u32) -> (u32, u32, u32) {
    let mut machine = machine(&instruction);
    machine.cpu.r[1..4].copy_from_slice(&[n, m, a]);
    machine.cpu.apsr = apsr;
    let cycles = machine.step().unwrap();
    (machine.cpu.r[0], machine.cpu.apsr, cycles)
}

/// A parallel addition or subtraction into r0 of r1 and r2, by op1 and,
/// in bits [7:4] of the second halfword, U and op2 (DDI 0403E.e A5.3.13
/// and A5.3.14).
fn parallel(op1: u16, b: u16) -> [u16; 2] {
    [0xFA81 | op1 << 4, 0xF002 | b << 4]
}

/// Each signed parallel addition and subtraction gives its lanes, and the
/// plain ones set GE where a lane is not negative. The saturating and
/// halving ones leave GE and Q as they are.
///
/// DDI 0403E.e A5.3.13 table A5-25, and A7.7.123 (SASX) and its
/// neighbours.
#[test]
fn signed_parallel_instructions_give_their_lanes_and_ge() {
    // op1, op2, Rn, Rm, Rd, GE.
    let cases: [(u16, u16, u32, u32, u32, u32); 18] = [
        // SADD16, SASX, SSAX, SSUB16, SADD8 and SSUB8.
        (0b001, 0b00, 0x7FFF_0001, 0x0001_FFFF, 0x8000_0000, 0b1111),
        (0b010, 0b00, 0x0002_0001, 0x0003_0004, 0x0006_FFFE, 0b1100),
        (0b110, 0b00, 0x0002_0001, 0x0003_0004, 0xFFFE_0004, 0b0011),
        (0b101, 0b00, 0x0001_0005, 0x0002_0003, 0xFFFF_0002, 0b0011),
        (0b000, 0b00, 0x7F80_01FF, 0x0180_FF01, 0x8000_0000, 0b1011),
        (0b100, 0b00, 0x0102_0304, 0x0201_0403, 0xFF01_FF01, 0b0101),
        // QADD16, QASX, QSAX, QSUB16, QADD8 and QSUB8.
        (0b001, 0b01, 0x7FFF_8000, 0x0001_FFFF, 0x7FFF_8000, 0b1010),
        (0b010, 0b01, 0x7FFF_8000, 0x0001_0001, 0x7FFF_8000, 0b1010),
        (0b110, 0b01, 0x8000_7FFF, 0x0001_0001, 0x8000_7FFF, 0b1010),
        (0b101, 0b01, 0x8000_7FFF, 0x0001_FFFF, 0x8000_7FFF, 0b1010),
        (0b000, 0b01, 0x7F80_0102, 0x01FF_0102, 0x7F80_0204, 0b1010),
        (0b100, 0b01, 0x807F_0505, 0x01FF_0306, 0x807F_02FF, 0b1010),
        // SHADD16, SHASX, SHSAX, SHSUB16, SHADD8 and SHSUB8.
        (0b001, 0b10, 0x7FFF_FFFF, 0x0001_FFFF, 0x4000_FFFF, 0b1010),
        (0b010, 0b10, 0x0004_0001, 0x0003_0002, 0x0003_FFFF, 0b1010),
        (0b110, 0b10, 0x0004_0001, 0x0003_0002, 0x0001_0002, 0b1010),
        (0b101, 0b10, 0x8000_0001, 0x7FFF_0003, 0x8000_FFFF, 0b1010),
        (0b000, 0b10, 0x7F80_0301, 0x7F80_0101, 0x7F80_0201, 0b1010),
        (0b100, 0b10, 0x0000_0100, 0x0000_0001, 0x0000_00FF, 0b1010),
    ];
    for (op1, op2, n, m, d, ge) in cases {
        let got = run_one(parallel(op1, op2), [n, m, 0], 0b1010 << 16);
        assert_eq!(got, (d, ge << 16, 1), "op1 {op1:03b}, op2 {op2:02b}");
    }
}

/// Each unsigned parallel addition and subtraction gives its lanes, and
/// the plain ones set GE where a sum carries or a difference does not
/// borrow.
///
/// DDI 0403E.e A5.3.14 table A5-26, and A7.7.192 (UASX) and its
/// neighbours.
#[test]
fn unsigned_parallel_instructions_give_their_lanes_and_ge() {
    let cases: [(u16, u16, u32, u32, u32, u32); 18] = [
        // UADD16, UASX, USAX, USUB16, UADD8 and USUB8.
        (0b001, 0b00, 0xFFFF_0001, 0x0001_0001, 0x0000_0002, 0b1100),
        (0b010, 0b00, 0x0001_0001, 0x0002_FFFF, 0x0000_FFFF, 0b1100),
        (0b110, 0b00, 0x0005_0001, 0x0002_0003, 0x0002_0003, 0b1100),
        (0b101, 0b00, 0x0001_0005, 0x0002_0003, 0xFFFF_0002, 0b0011),
        (0b000, 0b00, 0xFF01_80FF, 0x0101_8001, 0x0002_0000, 0b1011),
        (0b100, 0b00, 0x0102_0304, 0x0201_0403, 0xFF01_FF01, 0b0101),
        // UQADD16, UQASX, UQSAX, UQSUB16, UQADD8 and UQSUB8.
        (0b001, 0b01, 0xFFFF_0001, 0x0001_0001, 0xFFFF_0002, 0b1010),
        (0b010, 0b01, 0x0001_0001, 0x0002_FFFF, 0xFFFF_0000, 0b1010),
        (0b110, 0b01, 0x0001_FFFF, 0x0001_0002, 0x0000_FFFF, 0b1010),
        (0b101, 0b01, 0x0001_0005, 0x0002_0003, 0x0000_0002, 0b1010),
        (0b000, 0b01, 0xFF01_80FF, 0x0101_8001, 0xFF02_FFFF, 0b1010),
        (0b100, 0b01, 0x0102_0304, 0x0201_0403, 0x0001_0001, 0b1010),
        // UHADD16, UHASX, UHSAX, UHSUB16, UHADD8 and UHSUB8.
        (0b001, 0b10, 0xFFFF_0003, 0xFFFF_0001, 0xFFFF_0002, 0b1010),
        (0b010, 0b10, 0x0003_0001, 0x0003_0001, 0x0002_FFFF, 0b1010),
        (0b110, 0b10, 0x0001_0001, 0x0003_0003, 0xFFFF_0002, 0b1010),
        (0b101, 0b10, 0x0001_0005, 0x0002_0003, 0xFFFF_0001, 0b1010),
        (0b000, 0b10, 0xFF01_0203, 0xFF01_0201, 0xFF01_0202, 0b1010),
        (0b100, 0b10, 0x0000_0100, 0x0000_0001, 0x0000_00FF, 0b1010),
    ];
    for (op1, op2, n, m, d, ge) in cases {
        let got = run_one(parallel(op1, 0b100 | op2), [n, m, 0], 0b1010 << 16);
        assert_eq!(got, (d, ge << 16, 1), "op1 {op1:03b}, op2 {op2:02b}");
    }
}

/// The encodings left over in the tables of parallel instructions are
/// UNDEFINED: op1 011 and 111, and op2 11.
///
/// DDI 0403E.e A5.3.13 and A5.3.14: "Other encodings in this space are
/// UNDEFINED."
#[test]
fn unallocated_parallel_encodings_are_undefined() {
    for instruction in [parallel(0b011, 0), parallel(0b111, 0b100), parallel(0b001, 0b011)] {
        assert_eq!(hard_fault(&instruction, |_| {}), "an undefined instruction");
    }
}

/// QADD, QDADD, QSUB and QDSUB take Rm plus or minus Rn, doubled for QDADD
/// and QDSUB, saturated to 32 bits, and set Q where either step
/// saturates.
///
/// DDI 0403E.e A5.3.15 table A5-27, A7.7.102, A7.7.106, A7.7.107 and
/// A7.7.109.
#[test]
fn saturating_arithmetic_sets_q() {
    // op2, Rn, Rm, Rd, Q.
    let cases = [
        (0b00, 0x7FFF_FFFF, 1, 0x7FFF_FFFF, Q),
        (0b00, 2, 3, 5, 0),
        (0b10, 1, 0x8000_0000, 0x8000_0000, Q),
        (0b01, 0x4000_0000, 1, 0x7FFF_FFFF, Q),
        (0b11, 0x2000_0000, 0, 0xC000_0000, 0),
    ];
    for (op2, n, m, d, q) in cases {
        let got = run_one([0xFA81, 0xF082 | op2 << 4], [n, m, 0], 0);
        assert_eq!(got, (d, q, 1), "op2 {op2:02b}");
    }
}

/// SEL takes each byte from Rn where its GE bit is set, and from Rm where
/// not.
///
/// DDI 0403E.e A5.3.15 table A5-27, A7.7.128.
#[test]
fn sel_picks_bytes_by_ge() {
    let got = run_one([0xFAA1, 0xF082], [0x1122_3344, 0xAABB_CCDD, 0], 0b0101 << 16);
    assert_eq!(got, (0xAA22_CC44, 0b0101 << 16, 1));
}

/// The extends that add take a byte, a halfword or two bytes of Rm,
/// rotated, extended, and added to Rn. With Rn 1111, SXTB16 and UXTB16
/// extend two bytes without adding.
///
/// DDI 0403E.e A5.3.12 table A5-24, A7.7.179 to A7.7.181,
/// A7.7.183, A7.7.218 to A7.7.220 and A7.7.222.
#[test]
fn extends_add_to_rn() {
    // op1, Rn, rotation, Rm, Rd.
    let cases = [
        // SXTAH and UXTAH, rotated by 16.
        (0b0000, 1, 2, 0x8000_0000, 0xFFFF_8010),
        (0b0001, 1, 2, 0x8000_0000, 0x0000_8010),
        // SXTAB16 and UXTAB16.
        (0b0010, 1, 0, 0x0080_00FF, 0xFF81_0000),
        (0b0011, 1, 0, 0x0002_00FF, 0x0001_0100),
        // SXTAB, and UXTAB rotated by 8.
        (0b0100, 1, 0, 0x0000_0080, 0x0000_0080),
        (0b0101, 1, 1, 0x0000_0180, 0x0000_0101),
        // SXTB16, and UXTB16 rotated by 8.
        (0b0010, 15, 0, 0x0080_007F, 0xFF80_007F),
        (0b0011, 15, 1, 0x1280_347F, 0x0012_0034),
    ];
    for (op1, rn, rotation, m, d) in cases {
        let n = match (op1, rn) {
            (0b0000 | 0b0001, _) => 0x10,
            (0b0010, 1) => 0x0001_0001,
            (0b0011, 1) => 0xFFFF_0001,
            _ => 0x100,
        };
        let instruction = [0xFA00 | op1 << 4 | rn, 0xF082 | rotation << 4];
        assert_eq!(run_one(instruction, [n, m, 0], 0), (d, 0, 1), "op1 {op1:04b}, Rn {rn}");
    }
}

/// PKHBT takes the bottom halfword of Rn and the top of Rm shifted left.
/// PKHTB takes the top of Rn and the bottom of Rm shifted right
/// arithmetically, by 32 for a shift of 0.
///
/// DDI 0403E.e A5.3.11 table A5-22, A7.7.93.
#[test]
fn pkhbt_and_pkhtb_pack_halfwords() {
    // imm3, imm2, tb, Rm, Rd.
    let cases = [
        (0b100, 0b00, 0, 0x0000_3333, 0x3333_2222),
        (0b000, 0b00, 1, 0x8000_0000, 0x1111_FFFF),
        (0b100, 0b00, 1, 0x5555_0000, 0x1111_5555),
    ];
    for (imm3, imm2, tb, m, d) in cases {
        let instruction = [0xEAC1, imm3 << 12 | imm2 << 6 | tb << 5 | 2];
        assert_eq!(run_one(instruction, [0x1111_2222, m, 0], 0), (d, 0, 1));
    }
}

/// SSAT16 saturates each signed halfword to sat_imm+1 bits, and USAT16 to
/// sat_imm bits unsigned. Either sets Q where a halfword saturates.
///
/// DDI 0403E.e A5.3.3 table A5-12, A7.7.153 and A7.7.214.
#[test]
fn ssat16_and_usat16_saturate_halfwords() {
    // SSAT16 r0, #8, r1, and USAT16 r0, #8, r1.
    let ssat16 = run_one([0xF321, 0x0007], [0x7FFF_8000, 0, 0], 0);
    assert_eq!(ssat16, (0x007F_FF80, Q, 1));
    let usat16 = run_one([0xF3A1, 0x0008], [0x7FFF_8000, 0, 0], 0);
    assert_eq!(usat16, (0x00FF_0000, Q, 1));
    let within = run_one([0xF321, 0x0007], [0x0012_FFF0, 0, 0], 0);
    assert_eq!(within, (0x0012_FFF0, 0, 1));
}

/// USAD8 adds the absolute differences of the bytes of Rn and Rm, and
/// USADA8 adds Ra to them.
///
/// DDI 0403E.e A5.3.16 table A5-28, A7.7.211 and A7.7.212.
//
// Table A5-28 gives Ra 1111 as USADA8 and other Ra as USAD8, but the
// instruction pages A7.7.211 and A7.7.212 encode USAD8 with Ra 1111 and
// USADA8 with Ra as its accumulator, and Unicorn agrees with the pages.
// No hardware test settles it. The model follows the pages.
#[test]
fn usad8_sums_absolute_differences() {
    let operands = [0x01FF_0010, 0x0200_1000, 5];
    assert_eq!(run_one([0xFB71, 0xF002], operands, 0), (0x120, 0, 1));
    assert_eq!(run_one([0xFB71, 0x3002], operands, 0), (0x125, 0, 1));
}

/// A multiply of DDI 0403E.e A5.3.16 table A5-28 into r0 of r1 and r2,
/// with Ra `a`, by op1 and op2.
fn multiply(op1: u16, op2: u16, a: u16) -> [u16; 2] {
    [0xFB01 | op1 << 4, a << 12 | op2 << 4 | 2]
}

/// A long multiply of DDI 0403E.e A5.3.17 table A5-29 into r4 and r5 of
/// r1 and r2, by op1 and op2.
fn long_multiply(op1: u16, op2: u16) -> [u16; 2] {
    [0xFB81 | op1 << 4, 0x4502 | op2 << 4]
}

/// What a long multiply gives with Rn r1 = `n`, Rm r2 = `m`, RdLo r4 =
/// `lo` and RdHi r5 = `hi`: RdLo, RdHi, and its cycles.
fn run_long(instruction: [u16; 2], [n, m]: [u32; 2], [lo, hi]: [u32; 2]) -> (u32, u32, u32) {
    let mut machine = machine(&instruction);
    machine.cpu.r[1] = n;
    machine.cpu.r[2] = m;
    machine.cpu.r[4] = lo;
    machine.cpu.r[5] = hi;
    let cycles = machine.step().unwrap();
    (machine.cpu.r[4], machine.cpu.r[5], cycles)
}

/// SMUL<x><y> multiplies the halfwords that N and M pick, and SMLA<x><y>
/// adds Ra and sets Q where the sum overflows.
///
/// DDI 0403E.e A5.3.16 table A5-28, A7.7.136 and A7.7.148.
#[test]
fn halfword_multiplies_pick_their_halfwords() {
    let cases = [
        (0b00, [0xFFFE, 3, 0], 0xF, 0xFFFF_FFFA, 0),
        (0b01, [4, 0x0005_0000, 0], 0xF, 20, 0),
        (0b10, [0x8000_0000, 0x8000, 0], 0xF, 0x4000_0000, 0),
        (0b11, [0x0003_0000, 0xFFFF_0000, 0], 0xF, 0xFFFF_FFFD, 0),
        (0b00, [2, 3, 10], 3, 16, 0),
        (0b11, [0x8000_0000, 0x8000_0000, 0x4000_0000], 3, 0x8000_0000, Q),
    ];
    for (op2, operands, a, d, apsr) in cases {
        let instruction = multiply(0b001, op2, a);
        assert_eq!(run_one(instruction, operands, 0), (d, apsr, 1), "{instruction:04x?}");
    }
}

/// SMUAD and SMUSD add or subtract the products of the halfwords, with
/// those of Rm exchanged for the X forms. SMLAD and SMLSD add Ra. Each
/// sets Q where the result overflows 32 bits.
///
/// DDI 0403E.e A5.3.16 table A5-28, A7.7.137, A7.7.142, A7.7.147 and
/// A7.7.151.
#[test]
fn dual_multiplies_add_or_subtract_the_products() {
    let operands = [0x0002_0003, 0x0004_0005, 100];
    let cases = [
        (multiply(0b010, 0, 0xF), operands, 23, 0),
        (multiply(0b010, 1, 0xF), operands, 22, 0),
        (multiply(0b010, 0, 0xF), [0x8000_8000, 0x8000_8000, 0], 0x8000_0000, Q),
        (multiply(0b010, 0, 3), operands, 123, 0),
        (multiply(0b100, 0, 0xF), operands, 7, 0),
        (multiply(0b100, 1, 0xF), operands, 2, 0),
        (multiply(0b100, 0, 3), operands, 107, 0),
        (multiply(0b100, 0, 3), [0x8000, 0x8000, 0x4000_0000], 0x8000_0000, Q),
    ];
    for (instruction, operands, d, apsr) in cases {
        assert_eq!(run_one(instruction, operands, 0), (d, apsr, 1), "{instruction:04x?}");
    }
}

/// SMULW<y> takes bits [47:16] of Rn times a halfword of Rm, and SMLAW<y>
/// adds Ra and sets Q where the sum overflows.
///
/// DDI 0403E.e A5.3.16 table A5-28, A7.7.141 and A7.7.150.
#[test]
fn word_by_halfword_multiplies_keep_the_top_32_bits() {
    let cases = [
        (0, [0x0001_0000, 3, 0], 0xF, 3, 0),
        (1, [0xFFFF_0000, 0x0002_0000, 0], 0xF, 0xFFFF_FFFE, 0),
        (0, [0x0001_0000, 3, 5], 3, 8, 0),
        (0, [0x7FFF_FFFF, 0x7FFF, 0x7FFF_FFFF], 3, 0xBFFF_7FFE, Q),
    ];
    for (op2, operands, a, d, apsr) in cases {
        let instruction = multiply(0b011, op2, a);
        assert_eq!(run_one(instruction, operands, 0), (d, apsr, 1), "{instruction:04x?}");
    }
}

/// SMMUL keeps the most significant word of the product, SMMLA adds it to
/// Ra and SMMLS subtracts it from Ra, each rounded with R. None sets Q.
/// SMMLS without Ra is UNPREDICTABLE.
///
/// DDI 0403E.e A5.3.16 table A5-28, A7.7.144 to A7.7.146.
#[test]
fn most_significant_word_multiplies_round_with_r() {
    let operands = [0x4000_0000, 6, 10];
    let cases = [
        (multiply(0b101, 0, 0xF), 1),
        (multiply(0b101, 1, 0xF), 2),
        (multiply(0b101, 0, 3), 11),
        (multiply(0b101, 1, 3), 12),
        (multiply(0b110, 0, 3), 8),
        (multiply(0b110, 1, 3), 9),
    ];
    for (instruction, d) in cases {
        assert_eq!(run_one(instruction, operands, 0), (d, 0, 1), "{instruction:04x?}");
    }
    let what = "a DSP multiply with SP or PC";
    let fault = fault(&multiply(0b110, 0, 0xF), |_| {});
    assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE, what });
}

/// Bit 5 of the second halfword is 0 in all of these multiplies but
/// SMLA<x><y>, and the encodings with it set are UNDEFINED.
///
/// DDI 0403E.e A5.3.16: "Other encodings in this space are UNDEFINED."
#[test]
fn dsp_multiplies_with_bit_5_set_are_undefined() {
    for op1 in 0b010..=0b110 {
        assert_eq!(hard_fault(&multiply(op1, 0b10, 3), |_| {}), "an undefined instruction");
    }
}

/// SMLAL<x><y> adds the product of two halfwords to RdHi:RdLo, SMLALD
/// and SMLSLD the sum or difference of the dual products, and UMAAL the
/// unsigned product and both RdLo and RdHi. None sets Q.
///
/// DDI 0403E.e A5.3.17 table A5-29, A7.7.139, A7.7.140, A7.7.143 and
/// A7.7.202. 100166 0001-04 table 3-2 gives each one cycle.
#[test]
fn long_dsp_multiplies_accumulate_64_bits() {
    let dual = [0x0002_0003, 0x0004_0005];
    let cases = [
        (long_multiply(0b100, 0b1000), [0xFFFE, 3], [10, 0], (4, 0)),
        (long_multiply(0b100, 0b1001), [4, 0x0005_0000], [0xFFFF_FFF0, 0], (4, 1)),
        (long_multiply(0b100, 0b1010), [0x0003_0000, 0xFFFF], [0, 0], (0xFFFF_FFFD, !0)),
        (long_multiply(0b100, 0b1011), [0x8000_0000, 0x8000_0000], [!0, !0], (0x3FFF_FFFF, 0)),
        (long_multiply(0b100, 0b1100), dual, [!0, 0], (0x16, 1)),
        (long_multiply(0b100, 0b1101), dual, [1, 0], (23, 0)),
        (long_multiply(0b101, 0b1100), dual, [0, 0], (7, 0)),
        (long_multiply(0b101, 0b1101), dual, [0, 1], (2, 1)),
        (long_multiply(0b101, 0b1100), [0x7FFF_0000, 0x7FFF_0001], [0, 0], (0xC000_FFFF, !0)),
        (long_multiply(0b110, 0b0110), [!0, !0], [!0, !0], (!0, !0)),
        (long_multiply(0b110, 0b0110), [2, 3], [4, 5], (15, 0)),
    ];
    for (instruction, operands, accumulator, (lo, hi)) in cases {
        let result = run_long(instruction, operands, accumulator);
        assert_eq!(result, (lo, hi, 1), "{instruction:04x?}");
    }
}

/// A long DSP multiply into one register for both halves is
/// UNPREDICTABLE.
///
/// DDI 0403E.e A7.7.139: "if dHi == dLo then UNPREDICTABLE".
#[test]
fn a_long_dsp_multiply_into_one_register_is_unpredictable() {
    // SMLALBB r4, r4, r1, r2.
    let fault = fault(&[0xFBC1, 0x4482], |_| {});
    let what = "a long DSP multiply with SP, PC, or RdLo as RdHi";
    assert_eq!(fault, ComponentFault::Unpredictable { pc: CODE, what });
}

/// MSR writes the GE bits with bit 0 of its mask, and N, Z, C, V and Q
/// with bit 1. MRS of APSR reads GE back.
///
/// DDI 0403E.e B5.2.3 and B5.2.2.
#[test]
fn msr_and_mrs_move_the_ge_bits() {
    // MSR APSR_g, r1; MSR APSR_nzcvqg, r2; MRS r0, APSR; MSR APSR_nzcvq, r1.
    let program = [0xF381, 0x8400, 0xF382, 0x8C00, 0xF3EF, 0x8000, 0xF381, 0x8800];
    let mut m = machine(&program);
    m.cpu.r[1] = 0xFFFF_FFFF;
    m.cpu.r[2] = 0x5005_0000;
    m.step().unwrap();
    assert_eq!(m.cpu.apsr, GE);
    m.step().unwrap();
    m.step().unwrap();
    assert_eq!((m.cpu.apsr, m.cpu.r[0]), (0x5005_0000, 0x5005_0000));
    m.step().unwrap();
    assert_eq!(m.cpu.apsr, 0xF805_0000);
}

/// Exception entry stacks the GE bits with xPSR, and the return restores
/// them.
///
/// DDI 0403E.e B1.5.6, PushStack(), and B1.5.8, PopStack(): "if
/// HaveDSPExt() then APSR<19:16> = psr<19:16>".
#[test]
fn exceptions_keep_the_ge_bits() {
    let elf = thumb_asm!(
        cpu = "cortex-m4",
        "
            .word 0x20003000, main
            .org 4 * 11
            .word svc
            .org 4 * 48
            .thumb_func
        main:
            svc #0
            b .
            .thumb_func
        svc:
            msr apsr_g, r1
            bx lr
        "
    );
    let mut m = Machine::cortex_m4();
    m.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    m.reset().unwrap();
    m.cpu.apsr = 0b0110 << 16;
    m.step().unwrap();
    assert_eq!(m.mem.peek(m.cpu.sp() + 28, Size::Word).unwrap() & GE, 0b0110 << 16);
    m.step().unwrap();
    assert_eq!(m.cpu.apsr, 0);
    m.step().unwrap();
    assert_eq!(m.cpu.apsr, 0b0110 << 16);
}

/// On an ARMv7-M core without the DSP extension, its instructions are
/// UNDEFINED, and MSR of the GE bits is UNPREDICTABLE.
///
/// DDI 0403E.e A5.3.12 to A5.3.16, whose tables give these instructions as
/// "v7E-M", and B5.2.3: "if !HaveDSPExt() then UNPREDICTABLE".
#[test]
fn without_the_dsp_extension_its_instructions_are_undefined() {
    let instructions: [[u16; 2]; 10] = [
        parallel(0b001, 0),
        [0xFA81, 0xF082],
        [0xFAA1, 0xF082],
        [0xFA01, 0xF082],
        [0xEAC1, 0x4002],
        [0xF321, 0x0007],
        [0xFB71, 0xF002],
        [0xFA2F, 0xF082],
        multiply(0b001, 0, 0xF),
        long_multiply(0b100, 0b1000),
    ];
    let config = Config { dsp: false, stop_on_hard_fault: true, ..Config::cortex_m4f() };
    let without_dsp = |program: &[u16]| {
        let mut m = Machine::with_v7m_config(config);
        let mut image = Vec::new();
        image.extend(STACK_TOP.to_le_bytes());
        image.extend((CODE | 1).to_le_bytes());
        image.extend(program.iter().flat_map(|h| h.to_le_bytes()));
        m.load(&[Segment { addr: FLASH_BASE, data: image }]).unwrap();
        m.reset().unwrap();
        m.step()
    };
    for instruction in instructions {
        let why = "an undefined instruction";
        assert_eq!(
            without_dsp(&instruction),
            Err(ComponentFault::HardFault { pc: CODE, why }),
            "{instruction:04x?}"
        );
    }
    let fault = without_dsp(&[0xF381, 0x8400]).unwrap_err();
    assert!(matches!(fault, ComponentFault::Unpredictable { .. }), "{fault:?}");
}
