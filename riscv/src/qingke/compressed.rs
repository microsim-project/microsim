//! The 16-bit instructions of the QingKe V2A: the C extension, and WCH's own
//! loads and stores of bytes and halfwords, which it calls XW.
//!
//! WCH's manuals do not give the encodings of XW. Those here are from LLVM's
//! Xwchc extension, llvm/lib/Target/RISCV/RISCVInstrInfoXwch.td at commit
//! 3c5f929ad093. No test on hardware confirms them yet.

use crate::compressed::{self, bit, i_type, rd_short, rs1_short, s_type};
use crate::encoding::opcode;

// The widths in funct3 of loads and stores.
const LBU: u32 = 0b100;
const LHU: u32 = 0b101;
const SB: u32 = 0b000;
const SH: u32 = 0b001;

/// The 32-bit instruction that `c` stands for, or `None` if it is illegal.
pub(super) fn expand(c: u16) -> Option<u32> {
    xw(u32::from(c)).or_else(|| compressed::expand(c))
}

/// The instruction that `c` stands for if it is one of XW.
///
/// They are where the C extension has the loads and stores of doubles, and an
/// encoding it reserves.
fn xw(c: u32) -> Option<u32> {
    // rd′ of a load, rs2′ of a store.
    let data = rd_short(c);
    let base = rs1_short(c);
    let load = |imm, base, funct3| Some(i_type(imm, base, funct3, data, opcode::LOAD));
    let store = |imm, base, funct3| Some(s_type(imm, data, base, funct3));
    // uimm[0|4:3] in bits 12 to 10, uimm[2:1] in bits 6 and 5.
    let byte = bit(c, 12) | (c >> 7 & 0x18) | (c >> 4 & 0x6);
    // uimm[5:3] in bits 12 to 10, uimm[2:1] in bits 6 and 5.
    let half = (c >> 7 & 0x38) | (c >> 4 & 0x6);
    match (c & 3, c >> 13) {
        // QK.C.LBU, QK.C.SB, QK.C.LHU and QK.C.SH.
        (0b00, 0b001) => load(byte, base, LBU),
        (0b00, 0b101) => store(byte, base, SB),
        (0b10, 0b001) => load(half, base, LHU),
        (0b10, 0b101) => store(half, base, SH),
        // The same with the stack pointer for a base. Bits 10 to 7 have
        // uimm[3:0] for a byte and uimm[3:1|4] for a halfword.
        (0b00, 0b100) if c >> 11 & 3 == 0 => {
            let byte = c >> 7 & 0xF;
            let half = (c >> 7 & 0xE) | bit(c, 7) << 4;
            match c >> 5 & 3 {
                0b00 => load(byte, 2, LBU),
                0b01 => load(half, 2, LHU),
                0b10 => store(byte, 2, SB),
                _ => store(half, 2, SH),
            }
        }
        _ => None,
    }
}
