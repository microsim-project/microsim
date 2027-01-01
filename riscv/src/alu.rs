//! What the instructions of the base ISA and the M extension compute, the same
//! for each core.
//!
//! RISC-V unprivileged ISA 20191213, sections 2.4 to 2.6 and chapter 7.

use crate::Size;
use crate::encoding::{funct3, funct7, imm_i, sign_extend};

/// The register-immediate instruction `op` on `rs1`, or `None` if it is none
/// of the base ISA.
pub(crate) fn op_imm(op: u32, rs1: u32) -> Option<u32> {
    let imm = imm_i(op);
    let shamt = imm & 0x1F;
    Some(match (funct3(op), funct7(op)) {
        (0b000, _) => rs1.wrapping_add(imm),
        (0b010, _) => u32::from((rs1 as i32) < (imm as i32)),
        (0b011, _) => u32::from(rs1 < imm),
        (0b100, _) => rs1 ^ imm,
        (0b110, _) => rs1 | imm,
        (0b111, _) => rs1 & imm,
        (0b001, 0b000_0000) => rs1 << shamt,
        (0b101, 0b000_0000) => rs1 >> shamt,
        (0b101, 0b010_0000) => ((rs1 as i32) >> shamt) as u32,
        _ => return None,
    })
}

/// The register-register instruction `op` on `rs1` and `rs2`, or `None` if it
/// is none of the base ISA.
pub(crate) fn op(op: u32, rs1: u32, rs2: u32) -> Option<u32> {
    let shamt = rs2 & 0x1F;
    Some(match (funct7(op), funct3(op)) {
        (0b000_0000, 0b000) => rs1.wrapping_add(rs2),
        (0b010_0000, 0b000) => rs1.wrapping_sub(rs2),
        (0b000_0000, 0b001) => rs1 << shamt,
        (0b000_0000, 0b010) => u32::from((rs1 as i32) < (rs2 as i32)),
        (0b000_0000, 0b011) => u32::from(rs1 < rs2),
        (0b000_0000, 0b100) => rs1 ^ rs2,
        (0b000_0000, 0b101) => rs1 >> shamt,
        (0b010_0000, 0b101) => ((rs1 as i32) >> shamt) as u32,
        (0b000_0000, 0b110) => rs1 | rs2,
        (0b000_0000, 0b111) => rs1 & rs2,
        _ => return None,
    })
}

/// The result of the M extension's instruction `funct3` on `a` and `b`.
///
/// Division rounds towards zero, and the remainder takes the sign of the
/// dividend. Division by zero and signed overflow give the results of
/// RISC-V unprivileged ISA 20191213, table 7.1, without a trap.
pub(crate) fn muldiv(funct3: u32, a: u32, b: u32) -> u32 {
    let (signed_a, signed_b) = (i64::from(a as i32), i64::from(b as i32));
    match funct3 {
        0b000 => a.wrapping_mul(b),
        0b001 => ((signed_a * signed_b) >> 32) as u32,
        0b010 => ((signed_a * i64::from(b)) >> 32) as u32,
        0b011 => ((u64::from(a) * u64::from(b)) >> 32) as u32,
        0b100 if b == 0 => u32::MAX,
        0b100 => (a as i32).wrapping_div(b as i32) as u32,
        0b101 => a.checked_div(b).unwrap_or(u32::MAX),
        0b110 if b == 0 => a,
        0b110 => (a as i32).wrapping_rem(b as i32) as u32,
        _ => a.checked_rem(b).unwrap_or(a),
    }
}

/// Whether the branch `op` is taken, or `None` if it is no branch.
pub(crate) fn branch_taken(op: u32, rs1: u32, rs2: u32) -> Option<bool> {
    Some(match funct3(op) {
        0b000 => rs1 == rs2,
        0b001 => rs1 != rs2,
        0b100 => (rs1 as i32) < (rs2 as i32),
        0b101 => (rs1 as i32) >= (rs2 as i32),
        0b110 => rs1 < rs2,
        0b111 => rs1 >= rs2,
        _ => return None,
    })
}

/// The size of the load `op`, and whether it sign-extends, or `None` if it is
/// no load.
pub(crate) fn load_size(op: u32) -> Option<(Size, bool)> {
    Some(match funct3(op) {
        0b000 => (Size::Byte, true),
        0b001 => (Size::Half, true),
        0b010 => (Size::Word, false),
        0b100 => (Size::Byte, false),
        0b101 => (Size::Half, false),
        _ => return None,
    })
}

/// The size of the store `op`, or `None` if it is no store.
pub(crate) fn store_size(op: u32) -> Option<Size> {
    Some(match funct3(op) {
        0b000 => Size::Byte,
        0b001 => Size::Half,
        0b010 => Size::Word,
        _ => return None,
    })
}

/// The register value of a load of `size` that read `value`.
pub(crate) fn load_extend(value: u32, size: Size, signed: bool) -> u32 {
    match (size, signed) {
        (Size::Byte, true) => sign_extend(value, 8),
        (Size::Half, true) => sign_extend(value, 16),
        _ => value,
    }
}
