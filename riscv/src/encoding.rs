//! The encoding of RV32's 32-bit instructions: their opcodes, fields and
//! immediates.

/// The major opcodes, bits 6 to 0 of a 32-bit instruction.
///
/// RISC-V unprivileged ISA 20191213, table 24.1.
pub(crate) mod opcode {
    pub const LOAD: u32 = 0b000_0011;
    pub const CUSTOM_0: u32 = 0b000_1011;
    pub const MISC_MEM: u32 = 0b000_1111;
    pub const OP_IMM: u32 = 0b001_0011;
    pub const AUIPC: u32 = 0b001_0111;
    pub const STORE: u32 = 0b010_0011;
    pub const AMO: u32 = 0b010_1111;
    pub const OP: u32 = 0b011_0011;
    pub const LUI: u32 = 0b011_0111;
    pub const BRANCH: u32 = 0b110_0011;
    pub const JALR: u32 = 0b110_0111;
    pub const JAL: u32 = 0b110_1111;
    pub const SYSTEM: u32 = 0b111_0011;
}

// The fields and immediates of a 32-bit instruction.
//
// RISC-V unprivileged ISA 20191213, sections 2.2 and 2.3.

pub(crate) fn rd(op: u32) -> usize {
    (op >> 7 & 0x1F) as usize
}

pub(crate) fn rs1(op: u32) -> usize {
    (op >> 15 & 0x1F) as usize
}

pub(crate) fn rs2(op: u32) -> usize {
    (op >> 20 & 0x1F) as usize
}

pub(crate) fn funct3(op: u32) -> u32 {
    op >> 12 & 7
}

pub(crate) fn funct7(op: u32) -> u32 {
    op >> 25
}

pub(crate) fn imm_i(op: u32) -> u32 {
    ((op as i32) >> 20) as u32
}

pub(crate) fn imm_s(op: u32) -> u32 {
    (((op as i32) >> 20) as u32 & !0x1F) | (op >> 7 & 0x1F)
}

pub(crate) fn imm_b(op: u32) -> u32 {
    (((op as i32) >> 19) as u32 & !0xFFF)
        | (op << 4 & 0x800)
        | (op >> 20 & 0x7E0)
        | (op >> 7 & 0x1E)
}

pub(crate) fn imm_u(op: u32) -> u32 {
    op & !0xFFF
}

pub(crate) fn imm_j(op: u32) -> u32 {
    (((op as i32) >> 11) as u32 & !0xF_FFFF)
        | (op & 0xF_F000)
        | (op >> 9 & 0x800)
        | (op >> 20 & 0x7FE)
}

/// The low `bits` bits of `value`, sign-extended.
pub(crate) fn sign_extend(value: u32, bits: u32) -> u32 {
    let shift = 32 - bits;
    (((value << shift) as i32) >> shift) as u32
}
