//! Decoding: what an opcode is, with its prefix, before its operands are
//! fetched.
//!
//! The opcode map is regular. In the rows 0xA to 0xF the low nibble picks
//! the operation on A or an index register and the high nibble the
//! addressing mode. In the rows 0x0 to 0x7 the low nibble picks a
//! read-modify-write operation and the high nibble the mode. The prefixes
//! 0x72, 0x90, 0x91 and 0x92 change the mode: 0x90 swaps X for Y, and the
//! others select the long, indirect and indirect indexed modes. Each
//! instruction's bytes, cycles and length are in the detailed descriptions
//! of PM0044 rev 3, section 7.4.

/// An index register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Index {
    X,
    Y,
}

impl Index {
    pub(crate) fn other(self) -> Index {
        match self {
            Index::X => Index::Y,
            Index::Y => Index::X,
        }
    }
}

/// A prefix byte, which changes the opcode after it.
///
/// PM0044 rev 3, section 7.2.5.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Prefix {
    None,
    /// 0x72: long direct and long pointer modes.
    P72,
    /// 0x90: Y in place of X.
    P90,
    /// 0x91: short pointer modes indexed with Y.
    P91,
    /// 0x92: short pointer modes, and extended pointers.
    P92,
}

impl Prefix {
    /// The prefix that `byte` is, if it is one.
    pub(crate) fn of(byte: u8) -> Option<Prefix> {
        match byte {
            0x72 => Some(Prefix::P72),
            0x90 => Some(Prefix::P90),
            0x91 => Some(Prefix::P91),
            0x92 => Some(Prefix::P92),
            _ => None,
        }
    }

    /// The prefix byte, if any.
    pub(crate) fn byte(self) -> Option<u8> {
        match self {
            Prefix::None => None,
            Prefix::P72 => Some(0x72),
            Prefix::P90 => Some(0x90),
            Prefix::P91 => Some(0x91),
            Prefix::P92 => Some(0x92),
        }
    }
}

/// An addressing mode, by PM0044's names. The operand bytes that follow
/// the opcode are fetched later.
///
/// PM0044 rev 3, tables 16 and 17.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Mode {
    /// `#byte` or `#word`: the operand itself.
    Imm,
    /// `shortmem`: an address of one byte, in page 0.
    Short,
    /// `longmem`: an address of two bytes, in section 0.
    Long,
    /// `extmem`: an address of three bytes.
    Ext,
    /// `(X)`: the index register's value.
    Idx(Index),
    /// `(shortoff,X)`: the index register plus a byte.
    IdxShort(Index),
    /// `(longoff,X)`: the index register plus a word.
    IdxLong(Index),
    /// `(extoff,X)`: the index register plus a 24-bit offset.
    IdxExt(Index),
    /// `(shortoff,SP)`: SP plus a byte.
    Sp,
    /// `[shortptr.w]`: a word at an address of one byte.
    PtrShort,
    /// `[longptr.w]`: a word at an address of two bytes.
    PtrLong,
    /// `([shortptr.w],X)`: a word at an address of one byte, plus the
    /// index register.
    PtrShortIdx(Index),
    /// `([longptr.w],X)`: a word at an address of two bytes, plus the
    /// index register.
    PtrLongIdx(Index),
    /// `[longptr.e]`: a 24-bit address at an address of two bytes.
    PtrExt,
    /// `([longptr.e],X)`: a 24-bit address at an address of two bytes,
    /// plus the index register.
    PtrExtIdx(Index),
}

impl Mode {
    /// The bytes of the operand that follow the opcode, with `imm` bytes
    /// for an immediate.
    #[cfg(test)]
    pub(crate) fn operand_bytes(self, imm: u32) -> u32 {
        match self {
            Mode::Imm => imm,
            Mode::Idx(_) => 0,
            Mode::Short | Mode::IdxShort(_) | Mode::Sp | Mode::PtrShort | Mode::PtrShortIdx(_) => 1,
            Mode::Long
            | Mode::IdxLong(_)
            | Mode::PtrLong
            | Mode::PtrLongIdx(_)
            | Mode::PtrExt
            | Mode::PtrExtIdx(_) => 2,
            Mode::Ext | Mode::IdxExt(_) => 3,
        }
    }

    /// The index register the mode adds, if any.
    fn index(self) -> Option<Index> {
        match self {
            Mode::Idx(index)
            | Mode::IdxShort(index)
            | Mode::IdxLong(index)
            | Mode::IdxExt(index)
            | Mode::PtrShortIdx(index)
            | Mode::PtrLongIdx(index)
            | Mode::PtrExtIdx(index) => Some(index),
            _ => None,
        }
    }

    /// Whether the effective address is read from memory first.
    fn indirect(self) -> bool {
        matches!(
            self,
            Mode::PtrShort
                | Mode::PtrLong
                | Mode::PtrShortIdx(_)
                | Mode::PtrLongIdx(_)
                | Mode::PtrExt
                | Mode::PtrExtIdx(_)
        )
    }
}

/// An operation on A with a byte from memory or an immediate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Alu {
    Sub,
    Cp,
    Sbc,
    And,
    Bcp,
    Ld,
    Xor,
    Adc,
    Or,
    Add,
}

/// A read-modify-write operation on a byte or on an index register.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Rmw {
    Neg,
    Cpl,
    Srl,
    Rrc,
    Sra,
    Sll,
    Rlc,
    Dec,
    Inc,
    Tnz,
    Swap,
    Clr,
}

/// The condition of a relative jump.
///
/// PM0044 rev 3, section 7.4, JRxx.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Cond {
    /// JRT and JRA.
    True,
    False,
    /// JRUGT: C = 0 and Z = 0.
    Ugt,
    /// JRULE: C = 1 or Z = 1.
    Ule,
    /// JRNC and JRUGE.
    Nc,
    /// JRC and JRULT.
    C,
    Ne,
    Eq,
    /// JRNV.
    Nv,
    /// JRV.
    V,
    /// JRPL.
    Pl,
    /// JRMI.
    Mi,
    /// JRSGT: (Z or (N xor V)) = 0.
    Sgt,
    /// JRSLE: (Z or (N xor V)) = 1.
    Sle,
    /// JRSGE: (N xor V) = 0.
    Sge,
    /// JRSLT: (N xor V) = 1.
    Slt,
    /// JRNH.
    Nh,
    /// JRH.
    H,
    /// JRNM: the interrupt level is not 3.
    Nm,
    /// JRM: the interrupt level is 3.
    M,
    /// JRIL: the interrupt line is low.
    Il,
    /// JRIH: the interrupt line is high.
    Ih,
}

/// A register a byte moves to or from without memory.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Half {
    Xl,
    Xh,
    Yl,
    Yh,
}

/// An instruction, decoded from its prefix and opcode.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Op {
    /// An operation on A with a byte: ADD A,src and the like, LD A,src.
    Alu(Alu, Mode),
    /// LD dst,A.
    StoreA(Mode),
    /// CPW reg,src.
    Cpw(Index, Mode),
    /// LDW reg,src.
    Ldw(Index, Mode),
    /// LDW dst,reg.
    Stw(Index, Mode),
    /// ADDW reg,src.
    Addw(Index, Mode),
    /// SUBW reg,src.
    Subw(Index, Mode),
    /// ADDW SP,#byte.
    AddSp,
    /// SUB SP,#byte.
    SubSp,
    /// An operation on a byte in memory.
    Rmw(Rmw, Mode),
    /// An operation on A.
    RmwA(Rmw),
    /// An operation on an index register: NEGW, CPLW and the like.
    RmwW(Rmw, Index),
    /// JP dst.
    Jp(Mode),
    /// CALL dst.
    Call(Mode),
    /// JPF dst.
    Jpf(Mode),
    /// CALLF dst.
    Callf(Mode),
    /// CALLR dst.
    Callr,
    /// JRxx dst, JRA among them.
    Jr(Cond),
    /// LDF A,src.
    Ldf(Mode),
    /// LDF dst,A.
    Stf(Mode),
    /// MOV longmem,#byte.
    MovImm,
    /// MOV shortmem,shortmem.
    MovShort,
    /// MOV longmem,longmem.
    MovLong,
    /// BTJT or BTJF: jump if the bit at the position is `set`.
    Btj {
        pos: u8,
        set: bool,
    },
    /// BSET.
    Bset(u8),
    /// BRES.
    Bres(u8),
    /// BCPL.
    Bcpl(u8),
    /// BCCM.
    Bccm(u8),
    /// LD A,reg.
    LdFrom(Half),
    /// LD reg,A.
    LdTo(Half),
    /// LDW X,Y or LDW Y,X: to the first from the other.
    LdwRegs(Index),
    /// LDW SP,reg.
    LdwToSp(Index),
    /// LDW reg,SP.
    LdwFromSp(Index),
    /// EXG A,XL or EXG A,YL.
    ExgA(Index),
    /// EXG A,longmem.
    ExgMem,
    /// EXGW X,Y.
    Exgw,
    /// MUL reg,A.
    Mul(Index),
    /// DIV reg,A.
    Div(Index),
    /// DIVW X,Y.
    Divw,
    /// RRWA reg.
    Rrwa(Index),
    /// RLWA reg.
    Rlwa(Index),
    PushA,
    PushCc,
    /// PUSH #byte.
    PushImm,
    /// PUSH longmem.
    PushMem,
    PopA,
    PopCc,
    /// POP longmem.
    PopMem,
    Pushw(Index),
    Popw(Index),
    Ret,
    Retf,
    Iret,
    Int,
    Trap,
    Break,
    Ccf,
    Rcf,
    Scf,
    Rvf,
    Rim,
    Sim,
    Nop,
    Halt,
    Wfi,
    Wfe,
}

/// The operation in the rows 0xA to 0xF and row 0x1 by its column.
fn alu(column: u8) -> Option<Alu> {
    Some(match column {
        0x0 => Alu::Sub,
        0x1 => Alu::Cp,
        0x2 => Alu::Sbc,
        0x4 => Alu::And,
        0x5 => Alu::Bcp,
        0x6 => Alu::Ld,
        0x8 => Alu::Xor,
        0x9 => Alu::Adc,
        0xA => Alu::Or,
        0xB => Alu::Add,
        _ => return None,
    })
}

/// The read-modify-write operation in the rows 0x0 to 0x7 by its column.
fn rmw(column: u8) -> Option<Rmw> {
    Some(match column {
        0x0 => Rmw::Neg,
        0x3 => Rmw::Cpl,
        0x4 => Rmw::Srl,
        0x6 => Rmw::Rrc,
        0x7 => Rmw::Sra,
        0x8 => Rmw::Sll,
        0x9 => Rmw::Rlc,
        0xA => Rmw::Dec,
        0xC => Rmw::Inc,
        0xD => Rmw::Tnz,
        0xE => Rmw::Swap,
        0xF => Rmw::Clr,
        _ => return None,
    })
}

/// The mode of the rows 0xA to 0xF, by row and prefix, if the prefix goes
/// with the row.
fn data_mode(prefix: Prefix, row: u8) -> Option<Mode> {
    use Index::{X, Y};
    Some(match (prefix, row) {
        (Prefix::None | Prefix::P90, 0xA) => Mode::Imm,
        (Prefix::None | Prefix::P90, 0xB) => Mode::Short,
        (Prefix::None | Prefix::P90, 0xC) => Mode::Long,
        (Prefix::None, 0xD) => Mode::IdxLong(X),
        (Prefix::None, 0xE) => Mode::IdxShort(X),
        (Prefix::None, 0xF) => Mode::Idx(X),
        (Prefix::P90, 0xD) => Mode::IdxLong(Y),
        (Prefix::P90, 0xE) => Mode::IdxShort(Y),
        (Prefix::P90, 0xF) => Mode::Idx(Y),
        (Prefix::P92 | Prefix::P91, 0xC) => Mode::PtrShort,
        (Prefix::P92, 0xD) => Mode::PtrShortIdx(X),
        (Prefix::P91, 0xD) => Mode::PtrShortIdx(Y),
        (Prefix::P72, 0xC) => Mode::PtrLong,
        (Prefix::P72, 0xD) => Mode::PtrLongIdx(X),
        _ => return None,
    })
}

/// The mode of the rows 0x0 to 0x7 for a byte in memory, by row and
/// prefix. Row 0x4 without a prefix is A, and row 0x5 an index register,
/// which are not memory.
fn rmw_mode(prefix: Prefix, row: u8) -> Option<Mode> {
    use Index::{X, Y};
    Some(match (prefix, row) {
        (Prefix::None, 0x0) => Mode::Sp,
        (Prefix::None, 0x3) => Mode::Short,
        (Prefix::None, 0x6) => Mode::IdxShort(X),
        (Prefix::None, 0x7) => Mode::Idx(X),
        (Prefix::P72, 0x3) => Mode::PtrLong,
        (Prefix::P72, 0x4) => Mode::IdxLong(X),
        (Prefix::P72, 0x5) => Mode::Long,
        (Prefix::P72, 0x6) => Mode::PtrLongIdx(X),
        (Prefix::P90, 0x4) => Mode::IdxLong(Y),
        (Prefix::P90, 0x6) => Mode::IdxShort(Y),
        (Prefix::P90, 0x7) => Mode::Idx(Y),
        (Prefix::P91, 0x6) => Mode::PtrShortIdx(Y),
        (Prefix::P92, 0x3) => Mode::PtrShort,
        (Prefix::P92, 0x6) => Mode::PtrShortIdx(X),
        _ => return None,
    })
}

/// The index register of a word operation in the rows 0xA to 0xF and row
/// 0x1: X, or Y with the prefix 0x90 or 0x91.
///
/// With an indexed mode, CPW and LDW dst,reg take the other register, so
/// that `CPW Y,(X)` is 0xF3 and `LDW (X),Y` is 0xFF. LDW reg,src takes the
/// same one: `LDW X,(X)` is 0xFE. PM0044 rev 3, section 7.4, CPW and LDW.
fn word_register(prefix: Prefix, mode: Mode, same: bool) -> Index {
    match mode.index() {
        Some(index) if same => index,
        Some(index) => index.other(),
        None if matches!(prefix, Prefix::P90 | Prefix::P91) => Index::Y,
        None => Index::X,
    }
}

/// Decode an opcode after `prefix`. `None` if it is no instruction.
#[expect(clippy::too_many_lines, reason = "the STM8 opcode map, as one match")]
pub(crate) fn decode(prefix: Prefix, opcode: u8) -> Option<Op> {
    use Index::{X, Y};
    let row = opcode >> 4;
    let column = opcode & 0xF;
    let y = |x_op: Op, y_op: Op| match prefix {
        Prefix::None => Some(x_op),
        Prefix::P90 => Some(y_op),
        _ => None,
    };
    let none = |op: Op| (prefix == Prefix::None).then_some(op);

    match (prefix, opcode) {
        // The bit instructions, with the position in the opcode.
        (Prefix::P72, 0x00..=0x0F) => {
            return Some(Op::Btj { pos: column >> 1, set: column & 1 == 0 });
        }
        (Prefix::P72, 0x10..=0x1F) if column & 1 == 0 => return Some(Op::Bset(column >> 1)),
        (Prefix::P72, 0x10..=0x1F) => return Some(Op::Bres(column >> 1)),
        (Prefix::P90, 0x10..=0x1F) if column & 1 == 0 => return Some(Op::Bcpl(column >> 1)),
        (Prefix::P90, 0x10..=0x1F) => return Some(Op::Bccm(column >> 1)),

        // Word additions and subtractions that row and column do not give.
        (Prefix::None, 0x1C) => return Some(Op::Addw(X, Mode::Imm)),
        (Prefix::None, 0x1D) => return Some(Op::Subw(X, Mode::Imm)),
        (Prefix::P72, 0xA9) => return Some(Op::Addw(Y, Mode::Imm)),
        (Prefix::P72, 0xA2) => return Some(Op::Subw(Y, Mode::Imm)),
        (Prefix::P72, 0xBB) => return Some(Op::Addw(X, Mode::Long)),
        (Prefix::P72, 0xB0) => return Some(Op::Subw(X, Mode::Long)),
        (Prefix::P72, 0xB9) => return Some(Op::Addw(Y, Mode::Long)),
        (Prefix::P72, 0xB2) => return Some(Op::Subw(Y, Mode::Long)),
        (Prefix::P72, 0xFB) => return Some(Op::Addw(X, Mode::Sp)),
        (Prefix::P72, 0xF0) => return Some(Op::Subw(X, Mode::Sp)),
        (Prefix::P72, 0xF9) => return Some(Op::Addw(Y, Mode::Sp)),
        (Prefix::P72, 0xF2) => return Some(Op::Subw(Y, Mode::Sp)),
        (Prefix::None, 0x5B) => return Some(Op::AddSp),
        (Prefix::None, 0x52) => return Some(Op::SubSp),

        // Row 0x1: operations on A with (shortoff,SP), and word loads.
        (Prefix::None, 0x13) => return Some(Op::Cpw(X, Mode::Sp)),
        (Prefix::None, 0x16) => return Some(Op::Ldw(Y, Mode::Sp)),
        (Prefix::None, 0x17) => return Some(Op::Stw(Y, Mode::Sp)),
        (Prefix::None, 0x1E) => return Some(Op::Ldw(X, Mode::Sp)),
        (Prefix::None, 0x1F) => return Some(Op::Stw(X, Mode::Sp)),
        (Prefix::None, 0x10..=0x1B) => return alu(column).map(|alu| Op::Alu(alu, Mode::Sp)),
        (Prefix::None, 0x7B) => return Some(Op::Alu(Alu::Ld, Mode::Sp)),
        (Prefix::None, 0x6B) => return Some(Op::StoreA(Mode::Sp)),

        // Row 0x2: relative jumps.
        (Prefix::None | Prefix::P90, 0x20..=0x2F) => {
            let cond = match (prefix, column) {
                (Prefix::None, 0x0) => Cond::True,
                (Prefix::None, 0x1) => Cond::False,
                (Prefix::None, 0x2) => Cond::Ugt,
                (Prefix::None, 0x3) => Cond::Ule,
                (Prefix::None, 0x4) => Cond::Nc,
                (Prefix::None, 0x5) => Cond::C,
                (Prefix::None, 0x6) => Cond::Ne,
                (Prefix::None, 0x7) => Cond::Eq,
                (Prefix::None, 0x8) => Cond::Nv,
                (Prefix::None, 0x9) => Cond::V,
                (Prefix::None, 0xA) => Cond::Pl,
                (Prefix::None, 0xB) => Cond::Mi,
                (Prefix::None, 0xC) => Cond::Sgt,
                (Prefix::None, 0xD) => Cond::Sle,
                (Prefix::None, 0xE) => Cond::Sge,
                (Prefix::None, 0xF) => Cond::Slt,
                (_, 0x8) => Cond::Nh,
                (_, 0x9) => Cond::H,
                (_, 0xC) => Cond::Nm,
                (_, 0xD) => Cond::M,
                (_, 0xE) => Cond::Il,
                (_, 0xF) => Cond::Ih,
                _ => return None,
            };
            return Some(Op::Jr(cond));
        }

        // What else the rows 0x0 to 0x7 have beside read-modify-write.
        (_, 0x01) => return y(Op::Rrwa(X), Op::Rrwa(Y)),
        (_, 0x02) => return y(Op::Rlwa(X), Op::Rlwa(Y)),
        (_, 0x31) => return none(Op::ExgMem),
        (_, 0x32) => return none(Op::PopMem),
        (_, 0x35) => return none(Op::MovImm),
        (_, 0x3B) => return none(Op::PushMem),
        (_, 0x41) => return none(Op::ExgA(X)),
        (_, 0x42) => return y(Op::Mul(X), Op::Mul(Y)),
        (_, 0x45) => return none(Op::MovShort),
        (_, 0x4B) => return none(Op::PushImm),
        (_, 0x51) => return none(Op::Exgw),
        (_, 0x55) => return none(Op::MovLong),
        (_, 0x61) => return none(Op::ExgA(Y)),
        (_, 0x62) => return y(Op::Div(X), Op::Div(Y)),
        (_, 0x65) => return none(Op::Divw),

        // Rows 0x8 and 0x9.
        (_, 0x80) => return none(Op::Iret),
        (_, 0x81) => return none(Op::Ret),
        (_, 0x82) => return none(Op::Int),
        (_, 0x83) => return none(Op::Trap),
        (_, 0x84) => return none(Op::PopA),
        (_, 0x85) => return y(Op::Popw(X), Op::Popw(Y)),
        (_, 0x86) => return none(Op::PopCc),
        (_, 0x87) => return none(Op::Retf),
        (_, 0x88) => return none(Op::PushA),
        (_, 0x89) => return y(Op::Pushw(X), Op::Pushw(Y)),
        (_, 0x8A) => return none(Op::PushCc),
        (_, 0x8B) => return none(Op::Break),
        (_, 0x8C) => return none(Op::Ccf),
        (Prefix::None, 0x8D) => return Some(Op::Callf(Mode::Ext)),
        (Prefix::P92, 0x8D) => return Some(Op::Callf(Mode::PtrExt)),
        (_, 0x8E) => return none(Op::Halt),
        (Prefix::None, 0x8F) => return Some(Op::Wfi),
        (Prefix::P72, 0x8F) => return Some(Op::Wfe),
        (_, 0x93) => return y(Op::LdwRegs(X), Op::LdwRegs(Y)),
        (_, 0x94) => return y(Op::LdwToSp(X), Op::LdwToSp(Y)),
        (_, 0x95) => return y(Op::LdTo(Half::Xh), Op::LdTo(Half::Yh)),
        (_, 0x96) => return y(Op::LdwFromSp(X), Op::LdwFromSp(Y)),
        (_, 0x97) => return y(Op::LdTo(Half::Xl), Op::LdTo(Half::Yl)),
        (_, 0x98) => return none(Op::Rcf),
        (_, 0x99) => return none(Op::Scf),
        (_, 0x9A) => return none(Op::Rim),
        (_, 0x9B) => return none(Op::Sim),
        (_, 0x9C) => return none(Op::Rvf),
        (_, 0x9D) => return none(Op::Nop),
        (_, 0x9E) => return y(Op::LdFrom(Half::Xh), Op::LdFrom(Half::Yh)),
        (_, 0x9F) => return y(Op::LdFrom(Half::Xl), Op::LdFrom(Half::Yl)),

        // The far loads, jumps and calls, and CALLR, where the immediate
        // and short rows have no operation on A.
        (Prefix::None, 0xAC) => return Some(Op::Jpf(Mode::Ext)),
        (Prefix::P92, 0xAC) => return Some(Op::Jpf(Mode::PtrExt)),
        (Prefix::None, 0xAD) => return Some(Op::Callr),
        (Prefix::None, 0xBC) => return Some(Op::Ldf(Mode::Ext)),
        (Prefix::P92, 0xBC) => return Some(Op::Ldf(Mode::PtrExt)),
        (Prefix::None, 0xBD) => return Some(Op::Stf(Mode::Ext)),
        (Prefix::P92, 0xBD) => return Some(Op::Stf(Mode::PtrExt)),
        (Prefix::None, 0xAF) => return Some(Op::Ldf(Mode::IdxExt(X))),
        (Prefix::P90, 0xAF) => return Some(Op::Ldf(Mode::IdxExt(Y))),
        (Prefix::P92, 0xAF) => return Some(Op::Ldf(Mode::PtrExtIdx(X))),
        (Prefix::P91, 0xAF) => return Some(Op::Ldf(Mode::PtrExtIdx(Y))),
        (Prefix::None, 0xA7) => return Some(Op::Stf(Mode::IdxExt(X))),
        (Prefix::P90, 0xA7) => return Some(Op::Stf(Mode::IdxExt(Y))),
        (Prefix::P92, 0xA7) => return Some(Op::Stf(Mode::PtrExtIdx(X))),
        (Prefix::P91, 0xA7) => return Some(Op::Stf(Mode::PtrExtIdx(Y))),
        _ => {}
    }

    match row {
        0x0..=0x7 => {
            let op = rmw(column)?;
            match (prefix, row) {
                (Prefix::None, 0x4) => Some(Op::RmwA(op)),
                (Prefix::None, 0x5) => Some(Op::RmwW(op, X)),
                (Prefix::P90, 0x5) => Some(Op::RmwW(op, Y)),
                _ => rmw_mode(prefix, row).map(|mode| Op::Rmw(op, mode)),
            }
        }
        0xA..=0xF => {
            let mode = data_mode(prefix, row)?;
            // With 0x90 in the rows 0xA to 0xC, and 0x91 in row 0xC, only
            // CPW and LDW take Y. PM0044 rev 3, section 7.4.
            let y_only = matches!((prefix, row), (Prefix::P90, 0xA..=0xC) | (Prefix::P91, 0xC));
            if y_only && !matches!(column, 0x3 | 0xE | 0xF) {
                return None;
            }
            match column {
                0x3 => Some(Op::Cpw(word_register(prefix, mode, false), mode)),
                #[expect(clippy::match_same_arms, reason = "one arm per column of the opcode map")]
                0x7 if mode == Mode::Imm => None,
                0x7 => Some(Op::StoreA(mode)),
                0xC if matches!(mode, Mode::Imm | Mode::Short) => None,
                0xC => Some(Op::Jp(mode)),
                0xD if matches!(mode, Mode::Imm | Mode::Short) => None,
                0xD => Some(Op::Call(mode)),
                0xE => Some(Op::Ldw(word_register(prefix, mode, true), mode)),
                0xF if mode == Mode::Imm => None,
                0xF => Some(Op::Stw(word_register(prefix, mode, false), mode)),
                _ => alu(column).map(|alu| Op::Alu(alu, mode)),
            }
        }
        _ => None,
    }
}

impl Op {
    /// The bytes of operand that follow the opcode.
    #[cfg(test)]
    #[expect(clippy::match_same_arms, reason = "one arm per instruction, as the manual lists them")]
    pub(crate) fn operand_bytes(self) -> u32 {
        match self {
            Op::Alu(_, mode)
            | Op::StoreA(mode)
            | Op::Rmw(_, mode)
            | Op::Jp(mode)
            | Op::Call(mode)
            | Op::Jpf(mode)
            | Op::Callf(mode)
            | Op::Ldf(mode)
            | Op::Stf(mode) => mode.operand_bytes(1),
            Op::Cpw(_, mode)
            | Op::Ldw(_, mode)
            | Op::Stw(_, mode)
            | Op::Addw(_, mode)
            | Op::Subw(_, mode) => mode.operand_bytes(2),
            Op::AddSp | Op::SubSp | Op::Callr | Op::Jr(_) | Op::PushImm => 1,
            Op::MovImm => 3,
            Op::MovShort => 2,
            Op::MovLong => 4,
            Op::Btj { .. } => 3,
            Op::Bset(_) | Op::Bres(_) | Op::Bcpl(_) | Op::Bccm(_) => 2,
            Op::ExgMem | Op::PushMem | Op::PopMem => 2,
            Op::Int => 3,
            _ => 0,
        }
    }

    /// The cycles the instruction takes: for a jump, when it does not jump.
    ///
    /// PM0044 rev 3, section 7.4, gives them for each instruction and
    /// mode. DIV and DIVW take "2 to 17", and are given here as 17.
    // TODO: measure on an STM8S what the cycles of DIV and DIVW depend on.
    #[expect(clippy::match_same_arms, reason = "one arm per instruction, as the manual lists them")]
    pub(crate) fn cycles(self) -> u32 {
        let indirect =
            |mode: Mode, direct, indirect| if mode.indirect() { indirect } else { direct };
        match self {
            Op::Alu(_, mode) | Op::StoreA(mode) | Op::Rmw(_, mode) => indirect(mode, 1, 4),
            Op::Cpw(_, mode) | Op::Ldw(_, mode) | Op::Stw(_, mode) => indirect(mode, 2, 5),
            Op::Addw(..) | Op::Subw(..) | Op::AddSp => 2,
            Op::SubSp => 1,
            Op::RmwA(_) => 1,
            Op::RmwW(op, _) => match op {
                Rmw::Clr | Rmw::Dec | Rmw::Inc | Rmw::Swap => 1,
                _ => 2,
            },
            // JP ($10,Y) and JP ($1000,Y) take 2, but the modes with X 1.
            Op::Jp(Mode::IdxShort(Index::Y) | Mode::IdxLong(Index::Y)) => 2,
            Op::Jp(mode) => indirect(mode, 1, 5),
            Op::Call(mode) => indirect(mode, 4, 6),
            Op::Jpf(mode) => indirect(mode, 2, 6),
            Op::Callf(mode) => indirect(mode, 5, 8),
            Op::Callr => 4,
            // JRA and JRT take 2: their jump is always taken.
            Op::Jr(_) => 1,
            Op::Ldf(mode) => indirect(mode, 1, 5),
            Op::Stf(mode) => indirect(mode, 1, 4),
            Op::MovImm | Op::MovShort | Op::MovLong => 1,
            Op::Btj { .. } => 2,
            Op::Bset(_) | Op::Bres(_) | Op::Bcpl(_) | Op::Bccm(_) => 1,
            Op::LdFrom(_) | Op::LdTo(_) | Op::LdwRegs(_) | Op::LdwToSp(_) | Op::LdwFromSp(_) => 1,
            Op::ExgA(_) | Op::Exgw => 1,
            Op::ExgMem => 3,
            Op::Mul(_) => 4,
            Op::Div(_) | Op::Divw => 17,
            Op::Rrwa(_) | Op::Rlwa(_) => 1,
            Op::PushA | Op::PushCc | Op::PushImm | Op::PushMem => 1,
            Op::PopA | Op::PopCc | Op::PopMem => 1,
            Op::Pushw(_) | Op::Popw(_) => 2,
            Op::Ret => 4,
            Op::Retf => 5,
            Op::Iret => 11,
            Op::Int => 2,
            Op::Trap => 9,
            Op::Break | Op::Ccf | Op::Rcf | Op::Scf | Op::Rvf | Op::Rim | Op::Sim | Op::Nop => 1,
            Op::Halt | Op::Wfi => 10,
            Op::Wfe => 1,
        }
    }
}
