//! Executing one instruction: fetching its operands by their addressing
//! modes, doing the operation, and counting its cycles.
//!
//! SLAU144K section 3.3 for the addressing modes, section 3.4 for the
//! instructions, and section 3.4.4 for their cycles.

use crate::Bus;
use crate::alu::{self, Flags, Size};
use crate::cpu::{CG2, Cpu, PC, SP, SR, Stop, flag};
use crate::decode::{Cond, Instr, Op1, Op2, Src, Width, decode};

/// Where an operand is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Loc {
    Reg(u8),
    /// A constant of the constant generator, or an immediate.
    Const(u16),
    Mem(u16),
}

/// A source's addressing mode, as the cycle tables tell them apart.
/// SLAU144K tables 3-15 and 3-16.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum SrcMode {
    /// Rn, and the constant generator's constants.
    Register,
    /// @Rn.
    Indirect,
    /// @Rn+.
    Autoincrement,
    /// #N, with the value in the word after the instruction.
    Immediate,
    /// X(Rn), EDE and &EDE, with a word after the instruction.
    Indexed,
}

/// A destination's addressing mode, as table 3-16 tells them apart.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DstMode {
    /// Rm, but for the PC.
    Register,
    /// The PC.
    Pc,
    /// x(Rm), TONI and &TONI.
    Indexed,
}

/// A source operand once its address is known: where it is, its mode, and
/// the increment of an autoincrement, which comes after the operand is
/// read.
struct Operand {
    loc: Loc,
    mode: SrcMode,
    increment: Option<(u8, u16)>,
}

impl Cpu {
    /// Fetch, decode and execute the instruction at the PC.
    pub(crate) fn execute<B: Bus>(&mut self, bus: &mut B) -> Result<(), Stop> {
        let word = self.fetch(bus)?;
        let Some(instr) = decode(word) else {
            return Err(Stop::Illegal(u32::from(word)));
        };
        match instr {
            Instr::One { op, width, src, dst, indexed } => {
                self.format_one(bus, op, width, src, dst, indexed)
            }
            Instr::Two { op, width, operand } => self.format_two(bus, op, width, operand),
            Instr::Jump { cond, offset } => self.jump(cond, offset),
        }
    }

    /// Find a source operand, fetching its word if it has one. SLAU144K
    /// table 3-3, and table 3-2 for R2 and R3.
    fn source<B: Bus>(&mut self, bus: &mut B, src: Src, width: Width) -> Result<Operand, Stop> {
        let operand = |loc, mode| Operand { loc, mode, increment: None };
        Ok(match (src.reg, src.mode) {
            (CG2, mode) => {
                operand(Loc::Const([0, 1, 2, 0xFFFF][usize::from(mode)]), SrcMode::Register)
            }
            (SR, 2) => operand(Loc::Const(4), SrcMode::Register),
            (SR, 3) => operand(Loc::Const(8), SrcMode::Register),
            (reg, 0) => operand(Loc::Reg(reg), SrcMode::Register),
            (reg, 1) => operand(Loc::Mem(self.indexed(bus, reg)?), SrcMode::Indexed),
            (reg, 2) => operand(Loc::Mem(self.st.r[usize::from(reg)]), SrcMode::Indirect),
            (PC, _) => operand(Loc::Const(self.fetch(bus)?), SrcMode::Immediate),
            (reg, _) => {
                // The PC and SP go up by 2 even for a byte: they stay even.
                // SLAU144K section 3.4.6.34, POP.
                let by = if width == Width::Byte && reg != SP { 1 } else { 2 };
                Operand {
                    loc: Loc::Mem(self.st.r[usize::from(reg)]),
                    mode: SrcMode::Autoincrement,
                    increment: Some((reg, by)),
                }
            }
        })
    }

    /// The address of an indexed operand: the register plus the word after
    /// the instruction. With the PC, symbolic mode, the PC is the address
    /// of that word. With SR, absolute mode, the base is 0. SLAU144K
    /// sections 3.3.2 to 3.3.4.
    fn indexed<B: Bus>(&mut self, bus: &mut B, reg: u8) -> Result<u16, Stop> {
        let base = match reg {
            SR => 0,
            reg => self.st.r[usize::from(reg)],
        };
        let offset = self.fetch(bus)?;
        Ok(base.wrapping_add(offset))
    }

    /// Read an operand.
    fn load<B: Bus>(&mut self, bus: &mut B, loc: Loc, width: Width) -> Result<u16, Stop> {
        match loc {
            Loc::Reg(reg) => self.reg(reg, width),
            Loc::Const(value) => Ok(value & width.mask()),
            Loc::Mem(addr) => self.read(bus, addr, width),
        }
    }

    /// Write an operand. A constant is never written: the callers refuse
    /// one first.
    fn store<B: Bus>(
        &mut self,
        bus: &mut B,
        loc: Loc,
        width: Width,
        value: u16,
    ) -> Result<(), Stop> {
        match loc {
            Loc::Reg(reg) => self.set_reg(reg, width, value),
            Loc::Const(_) => unreachable!("a constant as a destination"),
            Loc::Mem(addr) => self.write(bus, addr, width, value),
        }
    }

    /// Read a source operand, then increment its register if it is @Rn+.
    fn read_source<B: Bus>(
        &mut self,
        bus: &mut B,
        operand: &Operand,
        width: Width,
    ) -> Result<u16, Stop> {
        let value = self.load(bus, operand.loc, width)?;
        if let Some((reg, by)) = operand.increment {
            let r = &mut self.st.r[usize::from(reg)];
            *r = r.wrapping_add(by);
        }
        Ok(value)
    }

    /// Set the status bits. V undefined leaves it so until it is set again.
    fn set_flags(&mut self, flags: Flags) {
        self.set_flag(flag::N, flags.n);
        self.set_flag(flag::Z, flags.z);
        self.set_flag(flag::C, flags.c);
        match flags.v {
            Some(v) => self.set_flag(flag::V, v),
            None => {
                self.set_flag(flag::V, false);
                self.st.v_known = false;
            }
        }
    }

    /// A double-operand instruction. SLAU144K section 3.4.1, and table 3-16
    /// for its cycles.
    fn format_one<B: Bus>(
        &mut self,
        bus: &mut B,
        op: Op1,
        width: Width,
        src: Src,
        dst: u8,
        indexed: bool,
    ) -> Result<(), Stop> {
        let source = self.source(bus, src, width)?;
        let s = self.read_source(bus, &source, width)?;
        // The destination's word comes after the source's, and an
        // autoincrement of the source is done by then: "ADD @R13+,20(R13)"
        // adds to the word "eleven words (20/2 + 2/2) above the pointer".
        // SLAU144K section 3.4.6.3.
        let (loc, mode) = match (indexed, dst) {
            (false, PC) => (Loc::Reg(PC), DstMode::Pc),
            (false, reg) => (Loc::Reg(reg), DstMode::Register),
            (true, CG2) => return Err(self.unpredictable("R3 as an indexed destination")),
            (true, reg) => (Loc::Mem(self.indexed(bus, reg)?), DstMode::Indexed),
        };
        // Known before the write, which waits in the last cycle.
        self.cycles = format_one_cycles(source.mode, mode);
        // BIC and BIS on SR, such as SETC, change only the bits of the
        // source, so V stays as undefined as it was unless they set or
        // clear it.
        let v_undefined_in_sr =
            matches!(op, Op1::Bic | Op1::Bis) && loc == Loc::Reg(SR) && !self.st.v_known;
        let d = match op.reads_dst() {
            true if v_undefined_in_sr => self.sr(),
            true => self.load(bus, loc, width)?,
            false => 0,
        };
        let carry = self.has(flag::C);
        let size = Size::from(width);
        let (wide_s, wide_d) = (u32::from(s), u32::from(d));
        let (result, flags) = match op {
            Op1::Mov => (s, None),
            Op1::Add => some(alu::add(wide_s, wide_d, false, size)),
            Op1::Addc => some(alu::add(wide_s, wide_d, carry, size)),
            Op1::Sub | Op1::Cmp => some(alu::add(!wide_s, wide_d, true, size)),
            Op1::Subc => some(alu::add(!wide_s, wide_d, carry, size)),
            Op1::Dadd => match alu::dadd(wide_s, wide_d, carry, size) {
                Some(done) => some(done),
                None => {
                    return Err(Stop::Fault(microsim_core::ComponentFault::Undefined {
                        what: "the result of DADD with a digit above 9",
                    }));
                }
            },
            Op1::Bit | Op1::And => some(alu::and(wide_s, wide_d, size)),
            Op1::Bic => (!s & d, None),
            Op1::Bis => (s | d, None),
            Op1::Xor => some(alu::xor(wide_s, wide_d, size)),
        };
        if op.writes_dst() {
            if op.sets_flags() && loc == Loc::Reg(SR) {
                return Err(
                    self.unpredictable("an instruction that sets the status bits writing SR")
                );
            }
            self.store(bus, loc, width, result)?;
            if v_undefined_in_sr {
                self.st.v_known = s & flag::V != 0;
            }
        }
        if let Some(flags) = flags {
            self.set_flags(flags);
        }
        Ok(())
    }

    /// A single-operand instruction. SLAU144K section 3.4.2, and table
    /// 3-15 for its cycles.
    fn format_two<B: Bus>(
        &mut self,
        bus: &mut B,
        op: Op2,
        width: Width,
        operand: Src,
    ) -> Result<(), Stop> {
        if op == Op2::Reti {
            return self.reti(bus);
        }
        let source = self.source(bus, operand, width)?;
        let shifts = !matches!(op, Op2::Push | Op2::Call);
        if shifts && matches!(source.loc, Loc::Const(_)) {
            return Err(self.unpredictable("RRA, RRC, SWPB or SXT on an immediate or a constant"));
        }
        // Known before the write, which waits in the last cycle.
        self.cycles = format_two_cycles(op, source.mode);
        match op {
            Op2::Push => {
                if operand.reg == SP {
                    return Err(self.unpredictable("PUSH of an operand that SP is or addresses"));
                }
                // SLAZ440K CPU4: "PUSH cannot use the internal constants
                // (CG) 4 and 8", which are SR in modes 10 and 11.
                if operand.reg == SR && operand.mode >= 2 {
                    return Err(self.unpredictable("PUSH #4 or PUSH #8 (SLAZ440K CPU4)"));
                }
                let value = self.read_source(bus, &source, width)?;
                self.push_width(bus, width, value)?;
            }
            Op2::Call => {
                // "dst is evaluated and stored", then the PC pushed.
                // SLAU144K section 3.4.6.9.
                let target = self.read_source(bus, &source, Width::Word)?;
                let pc = self.pc();
                self.push(bus, pc)?;
                self.st.r[usize::from(PC)] = target & !1;
            }
            _ => {
                let value = self.read_source(bus, &source, width)?;
                let carry = self.has(flag::C);
                let (wide, size) = (u32::from(value), Size::from(width));
                let (result, flags) = match op {
                    Op2::Rrc => some(alu::rrc(wide, carry, size)),
                    Op2::Rra => some(alu::rra(wide, size)),
                    Op2::Swpb => (value.rotate_left(8), None),
                    _ => some(alu::sxt(wide, Size::Word)),
                };
                if flags.is_some() && source.loc == Loc::Reg(SR) {
                    return Err(
                        self.unpredictable("an instruction that sets the status bits writing SR")
                    );
                }
                self.store(bus, source.loc, width, result)?;
                if let Some(flags) = flags {
                    self.set_flags(flags);
                }
            }
        }
        Ok(())
    }

    /// RETI: pop SR, then the PC. SLAU144K section 3.4.6.37, and table
    /// 3-14 for its 5 cycles.
    fn reti<B: Bus>(&mut self, bus: &mut B) -> Result<(), Stop> {
        let sr = self.pop(bus)?;
        self.set_reg(SR, Width::Word, sr)?;
        let pc = self.pop(bus)?;
        self.st.r[usize::from(PC)] = pc & !1;
        self.cycles = 5;
        Ok(())
    }

    /// A jump: "PCnew = PCold + 2 + PCoffset × 2" if the condition holds.
    /// Two cycles, taken or not. SLAU144K sections 3.4.3 and 3.4.4.3.
    fn jump(&mut self, cond: Cond, offset: i16) -> Result<(), Stop> {
        let taken = match cond {
            Cond::Ne => !self.has(flag::Z),
            Cond::Eq => self.has(flag::Z),
            Cond::Nc => !self.has(flag::C),
            Cond::C => self.has(flag::C),
            Cond::N => self.has(flag::N),
            Cond::Ge => self.has(flag::N) == self.v()?,
            Cond::L => self.has(flag::N) != self.v()?,
            Cond::Always => true,
        };
        if taken {
            let pc = self.pc().wrapping_add_signed(offset.wrapping_mul(2));
            self.st.r[usize::from(PC)] = pc;
        }
        self.cycles = 2;
        Ok(())
    }
}

/// A result with status bits. The ALU's result fits the operand's width.
fn some((result, flags): (u32, Flags)) -> (u16, Option<Flags>) {
    (result as u16, Some(flags))
}

/// The cycles of a double-operand instruction. SLAU144K table 3-16.
fn format_one_cycles(src: SrcMode, dst: DstMode) -> u32 {
    match (src, dst) {
        (SrcMode::Register, DstMode::Register) => 1,
        (SrcMode::Register | SrcMode::Indirect, DstMode::Pc)
        | (SrcMode::Indirect | SrcMode::Autoincrement | SrcMode::Immediate, DstMode::Register) => 2,
        (SrcMode::Autoincrement | SrcMode::Immediate | SrcMode::Indexed, DstMode::Pc)
        | (SrcMode::Indexed, DstMode::Register) => 3,
        (SrcMode::Register, DstMode::Indexed) => 4,
        (SrcMode::Indirect | SrcMode::Autoincrement | SrcMode::Immediate, DstMode::Indexed) => 5,
        (SrcMode::Indexed, DstMode::Indexed) => 6,
    }
}

/// The cycles of a single-operand instruction other than RETI. SLAU144K
/// table 3-15. RRA, RRC, SWPB and SXT have no immediate mode.
fn format_two_cycles(op: Op2, mode: SrcMode) -> u32 {
    match (op, mode) {
        (Op2::Push, SrcMode::Register) => 3,
        (Op2::Push, SrcMode::Indirect | SrcMode::Immediate)
        | (Op2::Call, SrcMode::Register | SrcMode::Indirect) => 4,
        (Op2::Push | Op2::Call, _) => 5,
        (_, SrcMode::Register) => 1,
        (_, SrcMode::Indirect | SrcMode::Autoincrement) => 3,
        (_, SrcMode::Indexed) => 4,
        (_, SrcMode::Immediate) => unreachable!("refused as unpredictable"),
    }
}
