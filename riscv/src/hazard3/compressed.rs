//! Hazard3's 16-bit instructions, as the 32-bit ones they stand for.
//!
//! Hazard3 runs each exactly as its 32-bit counterpart. RP2350 datasheet
//! f6dffdf503a8, section 3.8.7.4.
//!
//! Those of the C extension are in [`crate::compressed`]. Zcb adds more of
//! them. Zcmp's push, pop and register moves have no 32-bit counterpart: they
//! are sequences. Zc v1.0.3-1, chapters 2 and 3.

use crate::compressed::{self, bit, i_type, r_type, rd_short, rs1_short, s_type};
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

/// The 32-bit instruction that the 16-bit instruction `c` stands for.
pub(crate) fn expand(c: u16) -> Result<u32, NoExpansion> {
    if let Some(op) = compressed::expand(c) {
        return Ok(op);
    }
    let c = u32::from(c);
    if c & 3 == 0b10 && c >> 13 == 0b101 {
        return Err(zcmp(c).map_or(NoExpansion::Invalid, NoExpansion::Zcmp));
    }
    zcb(c).ok_or(NoExpansion::Invalid)
}

/// The 32-bit instruction that `c` stands for where the C extension reserves
/// its encoding.
fn zcb(c: u32) -> Option<u32> {
    let (rd, rs1) = (rd_short(c), rs1_short(c));
    match (c & 3, c >> 13) {
        // C.ADDI4SPN with nzuimm = 0: addi rd′, x2, 0.
        //
        // RISC-V unprivileged ISA 20191213, section 16.5, calls it reserved.
        // Hazard3's hdl/hazard3_instr_decompress.v at commit 86fc4e3 refuses
        // only the all-zero halfword and runs the rest. No test on hardware
        // settles it yet.
        (0b00, 0b000) if c != 0 => Some(i_type(0, 2, 0b000, rd, opcode::OP_IMM)),
        // Zcb's loads and stores, where C has a reserved encoding. uimm[0]
        // is in bit 6 for bytes, and uimm[1] in bit 5. Zc v1.0.3-1,
        // sections 2.1 to 2.5.
        (0b00, 0b100) => {
            let (uimm_byte, uimm_half) = (bit(c, 6) | bit(c, 5) << 1, bit(c, 5) << 1);
            match (c >> 10 & 7, bit(c, 6)) {
                // c.lbu, c.lhu and c.lh.
                (0b000, _) => Some(i_type(uimm_byte, rs1, 0b100, rd, opcode::LOAD)),
                (0b001, 0) => Some(i_type(uimm_half, rs1, 0b101, rd, opcode::LOAD)),
                (0b001, 1) => Some(i_type(uimm_half, rs1, 0b001, rd, opcode::LOAD)),
                // c.sb and c.sh.
                (0b010, _) => Some(s_type(uimm_byte, rd, rs1, 0b000)),
                (0b011, 0) => Some(s_type(uimm_half, rd, rs1, 0b001)),
                _ => None,
            }
        }
        // Zcb's c.mul: mul rd′, rd′, rs2′. Zc v1.0.3-1, section 2.12.
        (0b01, 0b100) if c >> 10 & 7 == 0b111 && c >> 5 & 3 == 0b10 => {
            Some(r_type(0b000_0001, rd, rs1, 0b000, rs1))
        }
        // Zcb's c.zext.b, c.sext.b, c.zext.h, c.sext.h and c.not, as
        // andi, the Zbb instructions and xori. zext.h is pack with
        // rs2 = x0. Zc v1.0.3-1, sections 2.6 to 2.11.
        (0b01, 0b100) if c >> 10 & 7 == 0b111 && c >> 5 & 3 == 0b11 => match c >> 2 & 7 {
            0b000 => Some(i_type(0xFF, rs1, 0b111, rs1, opcode::OP_IMM)),
            0b001 => Some(i_type(0x604, rs1, 0b001, rs1, opcode::OP_IMM)),
            0b010 => Some(r_type(0b000_0100, 0, rs1, 0b100, rs1)),
            0b011 => Some(i_type(0x605, rs1, 0b001, rs1, opcode::OP_IMM)),
            0b101 => Some(i_type(0xFFF, rs1, 0b100, rs1, opcode::OP_IMM)),
            _ => None,
        },
        _ => None,
    }
}
