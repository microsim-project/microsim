//! The C extension's 16-bit instructions, as the 32-bit ones they stand
//! for.
//!
//! Each RVC instruction expands into a base instruction. RISC-V unprivileged
//! ISA 20191213, chapter 16, with the encodings of tables 16.5 to 16.7.
//!
//! Hints expand like the instructions they share an encoding with, which
//! makes them no-ops. Reserved encodings, and those of the F and D
//! extensions, are no instructions here. A core may have instructions of its
//! own there.

use crate::encoding::{opcode, sign_extend};

/// Bit `n` of `c`.
pub(crate) fn bit(c: u32, n: u32) -> u32 {
    c >> n & 1
}

/// rd, or rs1, in bits 11 to 7.
pub(crate) fn rd_full(c: u32) -> u32 {
    c >> 7 & 0x1F
}

/// rs2 in bits 6 to 2.
pub(crate) fn rs2_full(c: u32) -> u32 {
    c >> 2 & 0x1F
}

/// rd′ or rs2′ in bits 4 to 2: one of x8 to x15. Table 16.2.
pub(crate) fn rd_short(c: u32) -> u32 {
    8 + (c >> 2 & 7)
}

/// rs1′ or rd′ in bits 9 to 7: one of x8 to x15. Table 16.2.
pub(crate) fn rs1_short(c: u32) -> u32 {
    8 + (c >> 7 & 7)
}

/// The 6-bit immediate of the CI format, imm[5] in bit 12 and imm[4:0] in
/// bits 6 to 2, sign-extended.
pub(crate) fn imm_ci(c: u32) -> u32 {
    sign_extend((c >> 7 & 0x20) | (c >> 2 & 0x1F), 6)
}

/// The offset of C.J and C.JAL, imm[11|4|9:8|10|6|7|3:1|5] in bits 12 to 2,
/// sign-extended.
pub(crate) fn imm_cj(c: u32) -> u32 {
    let imm = (c >> 1 & 0x800)
        | (c >> 7 & 0x10)
        | (c >> 1 & 0x300)
        | (c << 2 & 0x400)
        | (c >> 1 & 0x40)
        | (c << 1 & 0x80)
        | (c >> 2 & 0xE)
        | (c << 3 & 0x20);
    sign_extend(imm, 12)
}

/// The offset of C.BEQZ and C.BNEZ, imm[8|4:3] in bits 12 to 10 and
/// imm[7:6|2:1|5] in bits 6 to 2, sign-extended.
pub(crate) fn imm_cb(c: u32) -> u32 {
    let imm =
        (c >> 4 & 0x100) | (c >> 7 & 0x18) | (c << 1 & 0xC0) | (c >> 2 & 0x6) | (c << 3 & 0x20);
    sign_extend(imm, 9)
}

/// The offset of C.LW and C.SW: uimm[5:3] in bits 12 to 10, uimm[2] in bit
/// 6 and uimm[6] in bit 5.
pub(crate) fn uimm_word(c: u32) -> u32 {
    (c >> 7 & 0x38) | (c >> 4 & 0x4) | (c << 1 & 0x40)
}

// Base instructions in the formats of RISC-V unprivileged ISA 20191213,
// sections 2.2 and 2.3.

pub(crate) fn r_type(funct7: u32, rs2: u32, rs1: u32, funct3: u32, rd: u32) -> u32 {
    funct7 << 25 | rs2 << 20 | rs1 << 15 | funct3 << 12 | rd << 7 | opcode::OP
}

pub(crate) fn i_type(imm: u32, rs1: u32, funct3: u32, rd: u32, opcode: u32) -> u32 {
    (imm & 0xFFF) << 20 | rs1 << 15 | funct3 << 12 | rd << 7 | opcode
}

pub(crate) fn s_type(imm: u32, rs2: u32, rs1: u32, funct3: u32) -> u32 {
    (imm >> 5 & 0x7F) << 25
        | rs2 << 20
        | rs1 << 15
        | funct3 << 12
        | (imm & 0x1F) << 7
        | opcode::STORE
}

pub(crate) fn b_type(imm: u32, rs1: u32, funct3: u32) -> u32 {
    bit(imm, 12) << 31
        | (imm >> 5 & 0x3F) << 25
        | rs1 << 15
        | funct3 << 12
        | (imm >> 1 & 0xF) << 8
        | bit(imm, 11) << 7
        | opcode::BRANCH
}

pub(crate) fn j_type(imm: u32, rd: u32) -> u32 {
    bit(imm, 20) << 31
        | (imm >> 1 & 0x3FF) << 21
        | bit(imm, 11) << 20
        | (imm >> 12 & 0xFF) << 12
        | rd << 7
        | opcode::JAL
}

/// The 32-bit instruction that the 16-bit instruction `c` of the C extension
/// stands for, or `None` if it is none.
#[expect(clippy::too_many_lines, reason = "one match over the compressed encodings")]
pub(crate) fn expand(c: u16) -> Option<u32> {
    let c = u32::from(c);
    let funct3 = c >> 13;
    match (c & 3, funct3) {
        // C.ADDI4SPN: addi rd′, x2, nzuimm. nzuimm[5:4|9:6|2|3] in bits 12
        // to 5. Zero is reserved, and the all-zero halfword illegal.
        (0b00, 0b000) => {
            let imm = (c >> 7 & 0x30) | (c >> 1 & 0x3C0) | (c >> 4 & 0x4) | (c >> 2 & 0x8);
            if imm == 0 {
                return None;
            }
            Some(i_type(imm, 2, 0b000, rd_short(c), opcode::OP_IMM))
        }
        // C.LW: lw rd′, uimm(rs1′).
        (0b00, 0b010) => Some(i_type(uimm_word(c), rs1_short(c), 0b010, rd_short(c), opcode::LOAD)),
        // C.SW: sw rs2′, uimm(rs1′).
        (0b00, 0b110) => Some(s_type(uimm_word(c), rd_short(c), rs1_short(c), 0b010)),
        // C.FLD, C.FLW, C.FSD and C.FSW, and a reserved encoding.
        #[expect(
            clippy::match_same_arms,
            reason = "each reserved encoding has its own arm and reason"
        )]
        (0b00, _) => None,

        // C.ADDI, and C.NOP for rd = 0: addi rd, rd, imm.
        (0b01, 0b000) => Some(i_type(imm_ci(c), rd_full(c), 0b000, rd_full(c), opcode::OP_IMM)),
        // C.JAL: jal x1, offset.
        (0b01, 0b001) => Some(j_type(imm_cj(c), 1)),
        // C.LI: addi rd, x0, imm.
        (0b01, 0b010) => Some(i_type(imm_ci(c), 0, 0b000, rd_full(c), opcode::OP_IMM)),
        // C.ADDI16SP: addi x2, x2, nzimm. nzimm[9] in bit 12 and
        // nzimm[4|6|8:7|5] in bits 6 to 2. Zero is reserved.
        (0b01, 0b011) if rd_full(c) == 2 => {
            let imm = (c >> 3 & 0x200)
                | (c >> 2 & 0x10)
                | (c << 1 & 0x40)
                | (c << 4 & 0x180)
                | (c << 3 & 0x20);
            if imm == 0 {
                return None;
            }
            Some(i_type(sign_extend(imm, 10), 2, 0b000, 2, opcode::OP_IMM))
        }
        // C.LUI: lui rd, nzimm. nzimm[17] in bit 12 and nzimm[16:12] in bits
        // 6 to 2. Zero is reserved.
        (0b01, 0b011) => {
            let imm = imm_ci(c) << 12;
            if imm == 0 {
                return None;
            }
            Some(imm | rd_full(c) << 7 | opcode::LUI)
        }
        (0b01, 0b100) => {
            let rd = rs1_short(c);
            match (bit(c, 12), c >> 10 & 3, c >> 5 & 3) {
                // C.SRLI and C.SRAI. A shift of 32 or more is for custom
                // extensions on RV32.
                #[expect(
                    clippy::match_same_arms,
                    reason = "each reserved encoding has its own arm and reason"
                )]
                (1, 0b00 | 0b01, _) => None,
                (0, 0b00, _) => Some(i_type(rs2_full(c), rd, 0b101, rd, opcode::OP_IMM)),
                (0, 0b01, _) => Some(i_type(0x400 | rs2_full(c), rd, 0b101, rd, opcode::OP_IMM)),
                // C.ANDI: andi rd′, rd′, imm.
                (_, 0b10, _) => Some(i_type(imm_ci(c), rd, 0b111, rd, opcode::OP_IMM)),
                // C.SUB, C.XOR, C.OR and C.AND.
                (0, 0b11, op) => {
                    let (funct7, funct3) =
                        [(0b010_0000, 0b000), (0, 0b100), (0, 0b110), (0, 0b111)][op as usize];
                    Some(r_type(funct7, rd_short(c), rd, funct3, rd))
                }
                // C.SUBW and C.ADDW, which are RV64 only.
                _ => None,
            }
        }
        // C.J: jal x0, offset.
        (0b01, 0b101) => Some(j_type(imm_cj(c), 0)),
        // C.BEQZ and C.BNEZ: beq or bne rs1′, x0, offset.
        (0b01, 0b110 | 0b111) => Some(b_type(imm_cb(c), rs1_short(c), funct3 & 1)),

        // C.SLLI: slli rd, rd, shamt. A shift of 32 or more is for custom
        // extensions on RV32.
        (0b10, 0b000) => {
            if bit(c, 12) != 0 {
                return None;
            }
            Some(i_type(rs2_full(c), rd_full(c), 0b001, rd_full(c), opcode::OP_IMM))
        }
        // C.LWSP: lw rd, uimm(x2). uimm[5] in bit 12 and uimm[4:2|7:6] in
        // bits 6 to 2. rd = 0 is reserved.
        (0b10, 0b010) => {
            if rd_full(c) == 0 {
                return None;
            }
            let imm = (c >> 7 & 0x20) | (c >> 2 & 0x1C) | (c << 4 & 0xC0);
            Some(i_type(imm, 2, 0b010, rd_full(c), opcode::LOAD))
        }
        (0b10, 0b100) => match (bit(c, 12), rd_full(c), rs2_full(c)) {
            // C.JR with rs1 = 0 is reserved.
            (0, 0, 0) => None,
            // C.JR: jalr x0, 0(rs1).
            (0, rs1, 0) => Some(i_type(0, rs1, 0b000, 0, opcode::JALR)),
            // C.MV: add rd, x0, rs2.
            (0, rd, rs2) => Some(r_type(0, rs2, 0, 0b000, rd)),
            // C.EBREAK.
            (1, 0, 0) => Some(0x0010_0073),
            // C.JALR: jalr x1, 0(rs1).
            (1, rs1, 0) => Some(i_type(0, rs1, 0b000, 1, opcode::JALR)),
            // C.ADD: add rd, rd, rs2.
            (_, rd, rs2) => Some(r_type(0, rs2, rd, 0b000, rd)),
        },
        // C.SWSP: sw rs2, uimm(x2). uimm[5:2|7:6] in bits 12 to 7.
        (0b10, 0b110) => {
            let imm = (c >> 7 & 0x3C) | (c >> 1 & 0xC0);
            Some(s_type(imm, rs2_full(c), 2, 0b010))
        }
        // C.FLDSP, C.FLWSP, C.FSDSP and C.FSWSP.
        _ => None,
    }
}
