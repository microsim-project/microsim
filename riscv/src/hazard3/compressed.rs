//! The C extension's 16-bit instructions, as the 32-bit ones they stand
//! for.
//!
//! Each RVC instruction expands into a base instruction. RISC-V unprivileged
//! ISA 20191213, chapter 16, with the encodings of tables 16.5 to 16.7.
//! Hazard3 runs each exactly as its 32-bit counterpart. RP2350 datasheet
//! f6dffdf503a8, section 3.8.7.4.
//!
//! So does each instruction of Zcb, which adds more of them. Zcmp's push,
//! pop and register moves have no 32-bit counterpart: they are sequences.
//! Zc v1.0.3-1, chapters 2 and 3.
//!
//! Hints expand like the instructions they share an encoding with, which
//! makes them no-ops. Reserved encodings, and those of the F and D
//! extensions, which the RP2350 does not have, are no instructions.

use crate::encoding::opcode;

/// Why a 16-bit instruction has no 32-bit one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum NoExpansion {
    /// It is no instruction on the RP2350's Hazard3.
    Invalid,
    /// It is one of Zcmp, which stands for a sequence of them.
    Zcmp(Zcmp),
}

/// An instruction of Zcmp.
///
/// Zc v1.0.3-1, sections 3.7 to 3.12.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Zcmp {
    /// cm.push: store the first `regs` of [`STACK_REGS`] just below sp, and
    /// lower sp by `stack_adj`.
    Push { regs: usize, stack_adj: u32 },
    /// cm.pop, cm.popret and cm.popretz: load the registers cm.push stored,
    /// raise sp by `stack_adj`, and for the latter two return through ra,
    /// with a0 cleared for cm.popretz.
    Pop { regs: usize, stack_adj: u32, ret: bool, zero: bool },
    /// cm.mvsa01: move a0 into `r1` and a1 into `r2`.
    Mvsa01 { r1: usize, r2: usize },
    /// cm.mva01s: move `r1` into a0 and `r2` into a1.
    Mva01s { r1: usize, r2: usize },
}

/// The registers cm.push stores and cm.pop loads, in the order of their
/// addresses: ra, s0 to s11.
pub(crate) const STACK_REGS: [usize; 13] = [1, 8, 9, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27];

/// Bit `n` of `c`.
fn bit(c: u32, n: u32) -> u32 {
    c >> n & 1
}

fn sign_extend(value: u32, bits: u32) -> u32 {
    let shift = 32 - bits;
    (((value << shift) as i32) >> shift) as u32
}

/// rd, or rs1, in bits 11 to 7.
fn rd_full(c: u32) -> u32 {
    c >> 7 & 0x1F
}

/// rs2 in bits 6 to 2.
fn rs2_full(c: u32) -> u32 {
    c >> 2 & 0x1F
}

/// rd′ or rs2′ in bits 4 to 2: one of x8 to x15. Table 16.2.
fn rd_short(c: u32) -> u32 {
    8 + (c >> 2 & 7)
}

/// rs1′ or rd′ in bits 9 to 7: one of x8 to x15. Table 16.2.
fn rs1_short(c: u32) -> u32 {
    8 + (c >> 7 & 7)
}

/// The 6-bit immediate of the CI format, imm[5] in bit 12 and imm[4:0] in
/// bits 6 to 2, sign-extended.
fn imm_ci(c: u32) -> u32 {
    sign_extend((c >> 7 & 0x20) | (c >> 2 & 0x1F), 6)
}

/// The offset of C.J and C.JAL, imm[11|4|9:8|10|6|7|3:1|5] in bits 12 to 2,
/// sign-extended.
fn imm_cj(c: u32) -> u32 {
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
fn imm_cb(c: u32) -> u32 {
    let imm =
        (c >> 4 & 0x100) | (c >> 7 & 0x18) | (c << 1 & 0xC0) | (c >> 2 & 0x6) | (c << 3 & 0x20);
    sign_extend(imm, 9)
}

/// The offset of C.LW and C.SW: uimm[5:3] in bits 12 to 10, uimm[2] in bit
/// 6 and uimm[6] in bit 5.
fn uimm_word(c: u32) -> u32 {
    (c >> 7 & 0x38) | (c >> 4 & 0x4) | (c << 1 & 0x40)
}

/// The register an sreg number in bits 9 to 7 or 4 to 2 names: s0 to s7,
/// which are x8, x9 and x18 to x23.
///
/// Zc v1.0.3-1, section 3.11.
fn sreg(s: u32) -> usize {
    (if s < 2 { 8 + s } else { 16 + s }) as usize
}

/// The Zcmp instruction `c` in quadrant 2 with funct3 101, if it is one.
///
/// The register list rlist in bits 7 to 4 names ra and the first
/// rlist - 4 saved registers, except that 15 names all twelve. rlist 0
/// to 3 is reserved. The stack adjustment is the registers' size rounded
/// up to 16 bytes, plus 16 times spimm in bits 3 and 2. Zc v1.0.3-1,
/// section 3.7.
fn zcmp(c: u32) -> Option<Zcmp> {
    let rlist = c >> 4 & 0xF;
    let regs = match rlist {
        0..=3 => 0,
        15 => 13,
        _ => rlist as usize - 3,
    };
    let stack_adj = (4 * regs as u32).next_multiple_of(16) + 16 * (c >> 2 & 3);
    let (r1, r2) = (sreg(c >> 7 & 7), sreg(c >> 2 & 7));
    let zcmp = match (c >> 8 & 0x1F, c >> 10 & 7, c >> 5 & 3) {
        (0b11000, _, _) => Zcmp::Push { regs, stack_adj },
        (0b11010, _, _) => Zcmp::Pop { regs, stack_adj, ret: false, zero: false },
        (0b11110, _, _) => Zcmp::Pop { regs, stack_adj, ret: true, zero: false },
        (0b11100, _, _) => Zcmp::Pop { regs, stack_adj, ret: true, zero: true },
        (_, 0b011, 0b01) => return Some(Zcmp::Mvsa01 { r1, r2 }),
        (_, 0b011, 0b11) => return Some(Zcmp::Mva01s { r1, r2 }),
        _ => return None,
    };
    (regs > 0).then_some(zcmp)
}

// Base instructions in the formats of RISC-V unprivileged ISA 20191213,
// sections 2.2 and 2.3.

fn r_type(funct7: u32, rs2: u32, rs1: u32, funct3: u32, rd: u32) -> u32 {
    funct7 << 25 | rs2 << 20 | rs1 << 15 | funct3 << 12 | rd << 7 | opcode::OP
}

fn i_type(imm: u32, rs1: u32, funct3: u32, rd: u32, opcode: u32) -> u32 {
    (imm & 0xFFF) << 20 | rs1 << 15 | funct3 << 12 | rd << 7 | opcode
}

fn s_type(imm: u32, rs2: u32, rs1: u32, funct3: u32) -> u32 {
    (imm >> 5 & 0x7F) << 25
        | rs2 << 20
        | rs1 << 15
        | funct3 << 12
        | (imm & 0x1F) << 7
        | opcode::STORE
}

fn b_type(imm: u32, rs1: u32, funct3: u32) -> u32 {
    bit(imm, 12) << 31
        | (imm >> 5 & 0x3F) << 25
        | rs1 << 15
        | funct3 << 12
        | (imm >> 1 & 0xF) << 8
        | bit(imm, 11) << 7
        | opcode::BRANCH
}

fn j_type(imm: u32, rd: u32) -> u32 {
    bit(imm, 20) << 31
        | (imm >> 1 & 0x3FF) << 21
        | bit(imm, 11) << 20
        | (imm >> 12 & 0xFF) << 12
        | rd << 7
        | opcode::JAL
}

/// The 32-bit instruction that the 16-bit instruction `c` stands for.
#[expect(clippy::too_many_lines, reason = "one match over the compressed encodings")]
pub(crate) fn expand(c: u16) -> Result<u32, NoExpansion> {
    use NoExpansion::Invalid;

    let c = u32::from(c);
    let funct3 = c >> 13;
    match (c & 3, funct3) {
        // C.ADDI4SPN: addi rd′, x2, nzuimm. nzuimm[5:4|9:6|2|3] in bits 12
        // to 5. The all-zero halfword is illegal.
        //
        // RISC-V unprivileged ISA 20191213, section 16.5, calls nzuimm = 0
        // reserved. Hazard3's hdl/hazard3_instr_decompress.v at commit
        // 86fc4e3 refuses only the all-zero halfword and runs the rest as
        // addi rd′, x2, 0. No test on hardware settles it yet.
        (0b00, 0b000) => {
            if c == 0 {
                return Err(Invalid);
            }
            let imm = (c >> 7 & 0x30) | (c >> 1 & 0x3C0) | (c >> 4 & 0x4) | (c >> 2 & 0x8);
            Ok(i_type(imm, 2, 0b000, rd_short(c), opcode::OP_IMM))
        }
        // C.LW: lw rd′, uimm(rs1′).
        (0b00, 0b010) => Ok(i_type(uimm_word(c), rs1_short(c), 0b010, rd_short(c), opcode::LOAD)),
        // C.SW: sw rs2′, uimm(rs1′).
        (0b00, 0b110) => Ok(s_type(uimm_word(c), rd_short(c), rs1_short(c), 0b010)),
        // Zcb's loads and stores, where C has a reserved encoding. uimm[0]
        // is in bit 6 for bytes, and uimm[1] in bit 5. Zc v1.0.3-1,
        // sections 2.1 to 2.5.
        (0b00, 0b100) => {
            let (rd, rs1) = (rd_short(c), rs1_short(c));
            let (uimm_byte, uimm_half) = (bit(c, 6) | bit(c, 5) << 1, bit(c, 5) << 1);
            match (c >> 10 & 7, bit(c, 6)) {
                // c.lbu, c.lhu and c.lh.
                (0b000, _) => Ok(i_type(uimm_byte, rs1, 0b100, rd, opcode::LOAD)),
                (0b001, 0) => Ok(i_type(uimm_half, rs1, 0b101, rd, opcode::LOAD)),
                (0b001, 1) => Ok(i_type(uimm_half, rs1, 0b001, rd, opcode::LOAD)),
                // c.sb and c.sh.
                (0b010, _) => Ok(s_type(uimm_byte, rd, rs1, 0b000)),
                (0b011, 0) => Ok(s_type(uimm_half, rd, rs1, 0b001)),
                _ => Err(Invalid),
            }
        }
        // C.FLD, C.FLW, C.FSD and C.FSW.
        #[expect(
            clippy::match_same_arms,
            reason = "each reserved encoding has its own arm and reason"
        )]
        (0b00, _) => Err(Invalid),

        // C.ADDI, and C.NOP for rd = 0: addi rd, rd, imm.
        (0b01, 0b000) => Ok(i_type(imm_ci(c), rd_full(c), 0b000, rd_full(c), opcode::OP_IMM)),
        // C.JAL: jal x1, offset.
        (0b01, 0b001) => Ok(j_type(imm_cj(c), 1)),
        // C.LI: addi rd, x0, imm.
        (0b01, 0b010) => Ok(i_type(imm_ci(c), 0, 0b000, rd_full(c), opcode::OP_IMM)),
        // C.ADDI16SP: addi x2, x2, nzimm. nzimm[9] in bit 12 and
        // nzimm[4|6|8:7|5] in bits 6 to 2. Zero is reserved.
        (0b01, 0b011) if rd_full(c) == 2 => {
            let imm = (c >> 3 & 0x200)
                | (c >> 2 & 0x10)
                | (c << 1 & 0x40)
                | (c << 4 & 0x180)
                | (c << 3 & 0x20);
            if imm == 0 {
                return Err(Invalid);
            }
            Ok(i_type(sign_extend(imm, 10), 2, 0b000, 2, opcode::OP_IMM))
        }
        // C.LUI: lui rd, nzimm. nzimm[17] in bit 12 and nzimm[16:12] in bits
        // 6 to 2. Zero is reserved.
        (0b01, 0b011) => {
            let imm = imm_ci(c) << 12;
            if imm == 0 {
                return Err(Invalid);
            }
            Ok(imm | rd_full(c) << 7 | opcode::LUI)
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
                (1, 0b00 | 0b01, _) => Err(Invalid),
                (0, 0b00, _) => Ok(i_type(rs2_full(c), rd, 0b101, rd, opcode::OP_IMM)),
                (0, 0b01, _) => Ok(i_type(0x400 | rs2_full(c), rd, 0b101, rd, opcode::OP_IMM)),
                // C.ANDI: andi rd′, rd′, imm.
                (_, 0b10, _) => Ok(i_type(imm_ci(c), rd, 0b111, rd, opcode::OP_IMM)),
                // C.SUB, C.XOR, C.OR and C.AND.
                (0, 0b11, op) => {
                    let (funct7, funct3) =
                        [(0b010_0000, 0b000), (0, 0b100), (0, 0b110), (0, 0b111)][op as usize];
                    Ok(r_type(funct7, rd_short(c), rd, funct3, rd))
                }
                // Zcb's c.mul: mul rd′, rd′, rs2′. Zc v1.0.3-1, section 2.12.
                (1, 0b11, 0b10) => Ok(r_type(0b000_0001, rd_short(c), rd, 0b000, rd)),
                // Zcb's c.zext.b, c.sext.b, c.zext.h, c.sext.h and c.not, as
                // andi, the Zbb instructions and xori. zext.h is pack with
                // rs2 = x0. Zc v1.0.3-1, sections 2.6 to 2.11.
                (1, 0b11, 0b11) => match c >> 2 & 7 {
                    0b000 => Ok(i_type(0xFF, rd, 0b111, rd, opcode::OP_IMM)),
                    0b001 => Ok(i_type(0x604, rd, 0b001, rd, opcode::OP_IMM)),
                    0b010 => Ok(r_type(0b000_0100, 0, rd, 0b100, rd)),
                    0b011 => Ok(i_type(0x605, rd, 0b001, rd, opcode::OP_IMM)),
                    0b101 => Ok(i_type(0xFFF, rd, 0b100, rd, opcode::OP_IMM)),
                    _ => Err(Invalid),
                },
                // C.SUBW and C.ADDW, which are RV64 only.
                _ => Err(Invalid),
            }
        }
        // C.J: jal x0, offset.
        (0b01, 0b101) => Ok(j_type(imm_cj(c), 0)),
        // C.BEQZ and C.BNEZ: beq or bne rs1′, x0, offset.
        (0b01, 0b110 | 0b111) => Ok(b_type(imm_cb(c), rs1_short(c), funct3 & 1)),

        // C.SLLI: slli rd, rd, shamt. A shift of 32 or more is for custom
        // extensions on RV32.
        (0b10, 0b000) => {
            if bit(c, 12) != 0 {
                return Err(Invalid);
            }
            Ok(i_type(rs2_full(c), rd_full(c), 0b001, rd_full(c), opcode::OP_IMM))
        }
        // C.LWSP: lw rd, uimm(x2). uimm[5] in bit 12 and uimm[4:2|7:6] in
        // bits 6 to 2. rd = 0 is reserved.
        (0b10, 0b010) => {
            if rd_full(c) == 0 {
                return Err(Invalid);
            }
            let imm = (c >> 7 & 0x20) | (c >> 2 & 0x1C) | (c << 4 & 0xC0);
            Ok(i_type(imm, 2, 0b010, rd_full(c), opcode::LOAD))
        }
        (0b10, 0b100) => match (bit(c, 12), rd_full(c), rs2_full(c)) {
            // C.JR with rs1 = 0 is reserved.
            (0, 0, 0) => Err(Invalid),
            // C.JR: jalr x0, 0(rs1).
            (0, rs1, 0) => Ok(i_type(0, rs1, 0b000, 0, opcode::JALR)),
            // C.MV: add rd, x0, rs2.
            (0, rd, rs2) => Ok(r_type(0, rs2, 0, 0b000, rd)),
            // C.EBREAK.
            (1, 0, 0) => Ok(0x0010_0073),
            // C.JALR: jalr x1, 0(rs1).
            (1, rs1, 0) => Ok(i_type(0, rs1, 0b000, 1, opcode::JALR)),
            // C.ADD: add rd, rd, rs2.
            (_, rd, rs2) => Ok(r_type(0, rs2, rd, 0b000, rd)),
        },
        // C.SWSP: sw rs2, uimm(x2). uimm[5:2|7:6] in bits 12 to 7.
        (0b10, 0b110) => {
            let imm = (c >> 7 & 0x3C) | (c >> 1 & 0xC0);
            Ok(s_type(imm, rs2_full(c), 2, 0b010))
        }
        // Zcmp's instructions, where C.FSDSP would be.
        (0b10, 0b101) => Err(zcmp(c).map_or(Invalid, NoExpansion::Zcmp)),
        // C.FLDSP, C.FLWSP and C.FSWSP.
        _ => Err(Invalid),
    }
}
