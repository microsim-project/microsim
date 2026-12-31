//! What the base instructions compute, the same for each core.
//!
//! RISC-V unprivileged ISA 20191213, sections 2.4 to 2.6.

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
