//! Decoding CPUX's instructions: those of the MSP430 CPU, which
//! [`crate::decode`] decodes, the extension words that extend them, and the
//! instructions of CPUX's own.
//!
//! SLAU445I section 4.6.1 and the instruction map of table 4-20.

use crate::alu::Size;
use crate::decode::{self as base, Op2};

/// A word of an instruction, decoded: an instruction, or an extension
/// word, whose meaning depends on the word after it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Word {
    Instr(Instr),
    /// An extension word, 1800h to 1FFFh. SLAU445I section 4.5.2.
    Extension(u16),
}

/// An instruction of CPUX.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Instr {
    /// An instruction of the MSP430 CPU.
    Base(base::Instr),
    /// An MSP430 instruction of format I or II, but for CALL and RETI,
    /// after an extension word. SLAU445I sections 4.5.2.3 and 4.5.2.4.
    Extended { ext: Ext, size: Size, instr: base::Instr },
    /// MOVA, CMPA, ADDA or SUBA. SLAU445I section 4.5.2.6.
    Address { op: AddressOp, src: Operand, dst: Operand },
    /// RRCM, RRAM, RLAM or RRUM, by `n` from 1 to 4. SLAU445I figure 4-33.
    Rotate { op: RotateOp, n: u8, size: Size, dst: u8 },
    /// PUSHM: `n` registers from `reg` down. SLAU445I figure 4-32.
    Pushm { size: Size, n: u8, reg: u8 },
    /// POPM: `n` registers from `reg` up.
    Popm { size: Size, n: u8, reg: u8 },
    /// CALLA. SLAU445I figure 4-35.
    Calla(Operand),
}

/// What an extension word gives the instruction after it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Ext {
    /// With operands in registers only: how many times the instruction
    /// runs, and ZC, which has it use the carry bit as 0. SLAU445I table
    /// 4-11.
    Register { repeat: Repeat, zc: bool },
    /// Otherwise: bits 19 to 16 of the source's and of the destination's
    /// index, address or immediate. SLAU445I table 4-12.
    Other { src: u32, dst: u32 },
}

/// How many times an extended instruction in register mode runs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Repeat {
    /// This many, from 1 to 16.
    Times(u8),
    /// The low four bits of this register, plus 1.
    Register(u8),
}

/// The operation of an address instruction. SLAU445I table 4-16.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum AddressOp {
    Mova,
    Cmpa,
    Adda,
    Suba,
}

/// The operation of RRCM, RRAM, RLAM and RRUM. SLAU445I section 4.6.1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum RotateOp {
    Rrc,
    Rra,
    Rla,
    Rru,
}

/// An operand of an address instruction or of CALLA. Where the encoding
/// gives bits 19 to 16 of an address or an immediate, they are here, and
/// the low 16 bits are in the word after the instruction.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Operand {
    /// Rn.
    Register(u8),
    /// @Rn.
    Indirect(u8),
    /// @Rn+.
    Autoincrement(u8),
    /// x(Rn), with a 16-bit index.
    Indexed(u8),
    /// EDE of CALLA: the PC plus a 20-bit index.
    Symbolic(u32),
    /// &abs20.
    Absolute(u32),
    /// #imm20.
    Immediate(u32),
}

/// Decode a word at the start of an instruction, or `None` if it is not
/// one of CPUX. SLAU445I table 4-20.
pub(crate) fn decode(word: u16) -> Option<Word> {
    let instr = match word {
        0x0000..=0x0FFF => address(word)?,
        0x1340..=0x13FF => calla(word)?,
        0x1400..=0x17FF => {
            let (n, reg) = ((word >> 4 & 0xF) as u8 + 1, (word & 0xF) as u8);
            let size = if word & 0x0100 == 0 { Size::Address } else { Size::Word };
            if word & 0x0200 == 0 {
                Instr::Pushm { size, n, reg }
            } else {
                Instr::Popm { size, n, reg }
            }
        }
        0x1800..=0x1FFF => return Some(Word::Extension(word)),
        _ => Instr::Base(base::decode(word)?),
    };
    Some(Word::Instr(instr))
}

/// The address instructions and RRCM, RRAM, RLAM and RRUM: 0000h to 0FFFh.
/// SLAU445I section 4.6.1.
fn address(word: u16) -> Option<Instr> {
    let (high, dst) = (u32::from(word >> 8 & 0xF), (word & 0xF) as u8);
    let src = high as u8;
    let op = [AddressOp::Mova, AddressOp::Cmpa, AddressOp::Adda, AddressOp::Suba]
        [usize::from(word >> 4 & 0b11)];
    let mova = |src, dst| Some(Instr::Address { op: AddressOp::Mova, src, dst });
    match word >> 4 & 0xF {
        0x0 => mova(Operand::Indirect(src), Operand::Register(dst)),
        0x1 => mova(Operand::Autoincrement(src), Operand::Register(dst)),
        0x2 => mova(Operand::Absolute(high), Operand::Register(dst)),
        0x3 => mova(Operand::Indexed(src), Operand::Register(dst)),
        0x4 | 0x5 => {
            let op = [RotateOp::Rrc, RotateOp::Rra, RotateOp::Rla, RotateOp::Rru]
                [usize::from(word >> 8 & 0b11)];
            let size = if word & 0x0010 == 0 { Size::Address } else { Size::Word };
            Some(Instr::Rotate { op, n: (word >> 10 & 0b11) as u8 + 1, size, dst })
        }
        0x6 => mova(Operand::Register(src), Operand::Absolute(u32::from(dst))),
        0x7 => mova(Operand::Register(src), Operand::Indexed(dst)),
        0x8..=0xB => {
            Some(Instr::Address { op, src: Operand::Immediate(high), dst: Operand::Register(dst) })
        }
        _ => Some(Instr::Address { op, src: Operand::Register(src), dst: Operand::Register(dst) }),
    }
}

/// CALLA: 1340h to 13BFh, but for 13A0h to 13AFh. 13C0h to 13FFh are
/// reserved. SLAU445I section 4.6.1.
fn calla(word: u16) -> Option<Instr> {
    let (reg, high) = ((word & 0xF) as u8, u32::from(word & 0xF));
    let operand = match word >> 4 & 0xF {
        0x4 => Operand::Register(reg),
        0x5 => Operand::Indexed(reg),
        0x6 => Operand::Indirect(reg),
        0x7 => Operand::Autoincrement(reg),
        0x8 => Operand::Absolute(high),
        0x9 => Operand::Symbolic(high),
        0xB => Operand::Immediate(high),
        _ => return None,
    };
    Some(Instr::Calla(operand))
}

/// Decode the word after the extension word `ext`: `None` if `ext` does
/// not extend it, and an error naming what is not modelled if SLAU445I does
/// not settle what the two do.
///
/// An extension word extends the instructions of format I, and those of
/// format II but CALL and RETI. Its A/L bit and the instruction's B/W bit
/// give the size: 01 an address-word, 10 a word and 11 a byte. 00 is
/// reserved, but for SWPBX.A and SXTX.A, which have no byte form. SLAU445I
/// tables 4-11 and 4-12.
///
/// With every operand in register mode, bit 8 is ZC, bit 7 whether bits 3
/// to 0 are a register or the count of repetitions less 1, and bits 10, 9,
/// 5 and 4 are reserved. Otherwise bits 10 to 7 are bits 19 to 16 of the
/// source's word and bits 3 to 0 of the destination's, SLAU445I figure
/// 4-29, and bits 5 and 4 are reserved. The extension word of an operand
/// without a word has its bits clear.
///
/// Three things are not modelled, as the sources disagree. Bits 19 to 16
/// of the single operand of format II are in bits 3 to 0 by SLAU445I figure
/// 4-31 and SLAU144K figure 4-30, but in bits 10 to 7 for gas and for GDB's
/// simulator. Those of an extended instruction are taken as 0 only where
/// both are clear. And symbolic mode, whose base is the address of the
/// index by SLAU445I section 4.4.3.3, figure 4-23, but the address of the
/// extension word for gas.
pub(crate) fn extended(ext: u16, word: u16) -> Option<Result<Instr, &'static str>> {
    let instr = base::decode(word)?;
    let byte = word & 0x0040 != 0;
    let long = ext & 0x0040 == 0;
    let size = match instr {
        base::Instr::Two { op: Op2::Call | Op2::Reti, .. } | base::Instr::Jump { .. } => {
            return None;
        }
        base::Instr::Two { op: Op2::Swpb | Op2::Sxt, .. } if long => Size::Address,
        _ => match (long, byte) {
            (true, true) => Size::Address,
            (false, false) => Size::Word,
            (false, true) => Size::Byte,
            (true, false) => return Some(Err(RESERVED_SIZE)),
        },
    };
    Some(extension(ext, instr).map(|ext| Instr::Extended { ext, size, instr }))
}

/// What the extension word `ext` gives `instr`.
fn extension(ext: u16, instr: base::Instr) -> Result<Ext, &'static str> {
    let (registers, src_word, dst_word, symbolic) = match instr {
        base::Instr::One { src, dst, indexed, .. } => (
            src.mode == 0 && !indexed,
            has_word(src.reg, src.mode),
            indexed,
            (src.reg, src.mode) == (0, 1) || (dst, indexed) == (0, true),
        ),
        base::Instr::Two { operand, .. } => {
            (operand.mode == 0, false, false, (operand.reg, operand.mode) == (0, 1))
        }
        base::Instr::Jump { .. } => unreachable!("refused before"),
    };
    if registers {
        if ext & 0x0630 != 0 {
            return Err(RESERVED_BITS);
        }
        let low = (ext & 0xF) as u8;
        let repeat = if ext & 0x0080 == 0 { Repeat::Times(low + 1) } else { Repeat::Register(low) };
        return Ok(Ext::Register { repeat, zc: ext & 0x0100 != 0 });
    }
    let (src, dst) = (u32::from(ext >> 7 & 0xF), u32::from(ext & 0xF));
    let single = matches!(instr, base::Instr::Two { .. });
    if ext & 0x0030 != 0 {
        Err(RESERVED_BITS)
    } else if symbolic {
        Err("MSP430X symbolic mode, whose base SLAU445I puts at the index's word and gas at the \
             extension word")
    } else if single && src | dst != 0 {
        Err("bits 19 to 16 of an MSP430X single operand, which SLAU445I puts in bits 3 to 0 of \
             the extension word and gas in bits 10 to 7")
    } else if (src != 0 && !src_word) || (dst != 0 && !dst_word) {
        Err("an extension word with bits 19 to 16 for an operand without a word")
    } else {
        Ok(Ext::Other { src, dst })
    }
}

/// What an extension word with reserved bits set is.
const RESERVED_BITS: &str = "the reserved bits of an extension word";

/// What an extension word whose A/L and B/W bits are 00 is.
const RESERVED_SIZE: &str = "the reserved A/L and B/W bits 00 of an extension word";

/// Whether a source operand, or the single operand of format II, has a
/// word after the instruction: indexed, symbolic and absolute mode, and an
/// immediate, but not a constant of the constant generator. SLAU445I table
/// 4-2.
fn has_word(reg: u8, mode: u8) -> bool {
    match (reg, mode) {
        (3, _) | (2, 2 | 3) => false,
        (0, 3) => true,
        (_, mode) => mode == 1,
    }
}
