//! Decoding: what an instruction word is, before its operands are fetched.
//!
//! The instruction word has three formats: double operand (format I),
//! single operand (format II) and jumps. The top bits select the format and
//! the operation, and the rest the registers and addressing modes. SLAU144K
//! sections 3.4.1 to 3.4.3, and the instruction map of figure 3-12.

/// An operation of the double-operand format, opcode 4h to Fh.
///
/// SLAU144K section 3.4.1, table 3-11, and figure 3-12.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Op1 {
    Mov,
    Add,
    Addc,
    Subc,
    Sub,
    Cmp,
    Dadd,
    Bit,
    Bic,
    Bis,
    Xor,
    And,
}

impl Op1 {
    /// Whether the operation reads the destination: all but MOV, whose
    /// operation, src → dst, does not use it. SLAU144K table 3-11.
    pub(crate) fn reads_dst(self) -> bool {
        self != Op1::Mov
    }

    /// Whether the operation writes the destination: all but CMP and BIT,
    /// which only set the status bits. SLAU144K sections 3.4.6.7 and
    /// 3.4.6.14.
    pub(crate) fn writes_dst(self) -> bool {
        !matches!(self, Op1::Cmp | Op1::Bit)
    }

    /// Whether the operation sets the status bits: all but MOV, BIC and
    /// BIS. SLAU144K table 3-11.
    pub(crate) fn sets_flags(self) -> bool {
        !matches!(self, Op1::Mov | Op1::Bic | Op1::Bis)
    }
}

/// An operation of the single-operand format.
///
/// SLAU144K section 3.4.2, table 3-12, and figure 3-12.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Op2 {
    Rrc,
    Swpb,
    Rra,
    Sxt,
    Push,
    Call,
    Reti,
}

/// The condition of a jump.
///
/// SLAU144K section 3.4.3, table 3-13, and figure 3-12.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Cond {
    /// JNE, JNZ: Z clear.
    Ne,
    /// JEQ, JZ: Z set.
    Eq,
    /// JNC, JLO: C clear.
    Nc,
    /// JC, JHS: C set.
    C,
    /// JN: N set.
    N,
    /// JGE: N xor V clear.
    Ge,
    /// JL: N xor V set.
    L,
    /// JMP.
    Always,
}

/// Whether an operation is on bytes or words: the B/W bit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Width {
    Byte,
    Word,
}

impl Width {
    /// The bits a value of this width has.
    pub(crate) fn mask(self) -> u16 {
        match self {
            Width::Byte => 0x00FF,
            Width::Word => 0xFFFF,
        }
    }

    /// The most significant bit of a value of this width, its sign.
    pub(crate) fn sign(self) -> u16 {
        match self {
            Width::Byte => 0x0080,
            Width::Word => 0x8000,
        }
    }
}

/// A source operand, or the operand of a single-operand instruction: a
/// register and its two As bits.
///
/// SLAU144K section 3.3, table 3-3, and section 3.2.4, table 3-2, for what
/// As means with R2 and R3.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Src {
    pub reg: u8,
    pub mode: u8,
}

/// A decoded instruction word.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Instr {
    /// Double operand: the source, and the destination register with its
    /// Ad bit.
    One { op: Op1, width: Width, src: Src, dst: u8, indexed: bool },
    /// Single operand.
    Two { op: Op2, width: Width, operand: Src },
    /// A jump by `offset` words from the address after it.
    Jump { cond: Cond, offset: i16 },
}

/// Decode an instruction word, or `None` if it is not an instruction of
/// the MSP430 CPU.
///
/// The words below 1000h and from 1400h to 1FFFh are not in the CPU's
/// instruction map, figure 3-12 of SLAU144K: they are CPUX's. Of the
/// single-operand words, the map gives SWPB, SXT and CALL only as word
/// instructions, and RETI only as 1300h, without operand. Neither does it
/// give anything from 1380h.
pub(crate) fn decode(word: u16) -> Option<Instr> {
    match word >> 12 {
        0x0 => None,
        0x1 => decode_two(word),
        0x2 | 0x3 => {
            let cond = match (word >> 10) & 0b111 {
                0 => Cond::Ne,
                1 => Cond::Eq,
                2 => Cond::Nc,
                3 => Cond::C,
                4 => Cond::N,
                5 => Cond::Ge,
                6 => Cond::L,
                _ => Cond::Always,
            };
            // A signed 10-bit offset: shift it to the top and back.
            let offset = ((word << 6) as i16) >> 6;
            Some(Instr::Jump { cond, offset })
        }
        opcode => {
            let op = match opcode {
                0x4 => Op1::Mov,
                0x5 => Op1::Add,
                0x6 => Op1::Addc,
                0x7 => Op1::Subc,
                0x8 => Op1::Sub,
                0x9 => Op1::Cmp,
                0xA => Op1::Dadd,
                0xB => Op1::Bit,
                0xC => Op1::Bic,
                0xD => Op1::Bis,
                0xE => Op1::Xor,
                _ => Op1::And,
            };
            let src = Src { reg: ((word >> 8) & 0xF) as u8, mode: ((word >> 4) & 0b11) as u8 };
            Some(Instr::One {
                op,
                width: width(word),
                src,
                dst: (word & 0xF) as u8,
                indexed: word & 0x0080 != 0,
            })
        }
    }
}

/// The B/W bit, bit 6, of a format I or II word.
fn width(word: u16) -> Width {
    if word & 0x0040 != 0 { Width::Byte } else { Width::Word }
}

/// A single-operand word: 1000h to 13FFh.
fn decode_two(word: u16) -> Option<Instr> {
    if word >= 0x1400 {
        return None;
    }
    let width = width(word);
    let op = match (word >> 7) & 0b111 {
        0 => Op2::Rrc,
        1 if width == Width::Word => Op2::Swpb,
        2 => Op2::Rra,
        3 if width == Width::Word => Op2::Sxt,
        4 => Op2::Push,
        5 if width == Width::Word => Op2::Call,
        6 if word == 0x1300 => Op2::Reti,
        _ => return None,
    };
    let operand = Src { reg: (word & 0xF) as u8, mode: ((word >> 4) & 0b11) as u8 };
    Some(Instr::Two { op, width, operand })
}
