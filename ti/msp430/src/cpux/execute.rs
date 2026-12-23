//! Executing one instruction of CPUX: fetching its operands by their
//! addressing modes, doing the operation, and counting its cycles.
//!
//! SLAU445I section 4.4 for the addressing modes, sections 4.5 and 4.6 for
//! the instructions, and section 4.5 for their cycles.

use microsim_core::ComponentFault;

use super::decode::{self, AddressOp, Ext, Instr, Operand, Repeat, RotateOp, Word};
use super::{ADDRESS, CG2, Cpux, PC, SP, SR};
use crate::Bus;
use crate::alu::{self, Flags, Size};
use crate::cpu::{Stop, flag};
use crate::decode::{Cond, Instr as Base, Op1, Op2, Src};

/// Where an operand is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Loc {
    Reg(u8),
    /// A constant of the constant generator, or an immediate.
    Const(u32),
    Mem(u32),
}

/// A source's addressing mode, as the cycle tables tell them apart.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    /// Rn, and the constant generator's constants.
    Register,
    /// @Rn and @Rn+.
    Indirect,
    /// #N, with the value in the word after the instruction.
    Immediate,
    /// x(Rn) and EDE, with the register.
    Indexed(u8),
    /// &EDE.
    Absolute,
}

/// A destination's addressing mode, as the cycle tables tell them apart.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Dst {
    /// Rm, but for the PC.
    Register,
    /// The PC.
    Pc,
    /// x(Rm), EDE and &EDE.
    Memory,
}

/// A source operand once its address is known: where it is, its mode, and
/// the increment of an autoincrement, which comes after the operand is
/// read.
struct Source {
    loc: Loc,
    mode: Mode,
    increment: Option<(u8, u32)>,
}

impl Cpux {
    /// Fetch, decode and execute the instruction at the PC.
    pub(crate) fn execute<B: Bus>(&mut self, bus: &mut B) -> Result<(), Stop> {
        let word = self.fetch(bus)?;
        let instr = match decode::decode(word).ok_or(Stop::Illegal(u32::from(word)))? {
            Word::Instr(instr) => instr,
            Word::Extension(ext) => {
                let next = self.fetch(bus)?;
                let both = u32::from(ext) << 16 | u32::from(next);
                match decode::extended(ext, next).ok_or(Stop::Illegal(both))? {
                    Ok(instr) => instr,
                    Err(what) => return Err(self.unsupported(what)),
                }
            }
        };
        match instr {
            Instr::Base(Base::One { op, width, src, dst, indexed }) => {
                self.format_one(bus, op, Size::from(width), (src, None), (dst, indexed, None))
            }
            Instr::Base(Base::Two { op, width, operand }) => {
                self.format_two(bus, op, Size::from(width), operand, None)
            }
            Instr::Base(Base::Jump { cond, offset }) => {
                self.cpu40(bus)?;
                self.jump(cond, offset)
            }
            Instr::Extended { ext: Ext::Register { repeat, zc }, size, instr } => {
                self.repeat(bus, instr, size, repeat, zc)
            }
            Instr::Extended { ext: Ext::Other { src: high, dst: dst_high }, size, instr } => {
                match instr {
                    Base::One { op, src, dst, indexed, .. } => self.format_one(
                        bus,
                        op,
                        size,
                        (src, Some(high)),
                        (dst, indexed, Some(dst_high)),
                    ),
                    Base::Two { op, operand, .. } => {
                        self.format_two(bus, op, size, operand, Some(dst_high))
                    }
                    Base::Jump { .. } => unreachable!("an extension word does not extend jumps"),
                }
            }
            Instr::Address { op, src, dst } => self.address(bus, op, src, dst),
            Instr::Rotate { op, n, size, dst } => self.rotate(op, n, size, dst),
            Instr::Pushm { size, n, reg } => self.pushm(bus, size, n, reg),
            Instr::Popm { size, n, reg } => self.popm(bus, size, n, reg),
            Instr::Calla(operand) => self.calla(bus, operand),
        }
    }

    /// Find a source operand, fetching its word if it has one. `high` is
    /// the extension word's bits 19 to 16 for it, if there is one. SLAU445I
    /// section 4.4, and table 4-2 for R2 and R3.
    fn source<B: Bus>(
        &mut self,
        bus: &mut B,
        src: Src,
        size: Size,
        high: Option<u32>,
    ) -> Result<Source, Stop> {
        let operand = |loc, mode| Source { loc, mode, increment: None };
        Ok(match (src.reg, src.mode) {
            (CG2, mode) => {
                let constant = [0, 1, 2, size.mask()][usize::from(mode)];
                operand(Loc::Const(constant), Mode::Register)
            }
            (SR, 2) => operand(Loc::Const(4), Mode::Register),
            (SR, 3) => operand(Loc::Const(8), Mode::Register),
            (reg, 0) => operand(Loc::Reg(reg), Mode::Register),
            (SR, _) => operand(Loc::Mem(self.indexed(bus, SR, high)?), Mode::Absolute),
            (reg, 1) => operand(Loc::Mem(self.indexed(bus, reg, high)?), Mode::Indexed(reg)),
            (PC, 2) => return Err(self.cpu22()),
            (reg, 2) => operand(Loc::Mem(self.st.r[usize::from(reg)]), Mode::Indirect),
            (PC, _) => operand(Loc::Const(self.immediate(bus, high)?), Mode::Immediate),
            (reg, _) => {
                // SP goes up by 2 even for a byte: it stays even. SLAU445I
                // section 4.6.3.20, POPX.
                let by = match size {
                    Size::Byte if reg != SP => 1,
                    Size::Byte | Size::Word => 2,
                    Size::Address => 4,
                };
                Source {
                    loc: Loc::Mem(self.st.r[usize::from(reg)]),
                    mode: Mode::Indirect,
                    increment: Some((reg, by)),
                }
            }
        })
    }

    /// The address of an indexed operand: the register plus the word after
    /// the instruction. With the PC, symbolic mode, the PC is the address
    /// of that word. With SR, absolute mode, the base is 0.
    ///
    /// With an extension word, `high` is the index's bits 19 to 16, and the
    /// sum is 20 bits wide. Without, the index is 16 bits: added to a
    /// register below 10000h, the sum is cut to 16 bits, and added to one
    /// above, the index is sign extended. SLAU445I sections 4.4.2 to 4.4.4.
    fn indexed<B: Bus>(&mut self, bus: &mut B, reg: u8, high: Option<u32>) -> Result<u32, Stop> {
        let base = match reg {
            SR => 0,
            reg => self.st.r[usize::from(reg)],
        };
        let low = u32::from(self.fetch(bus)?);
        Ok(match high {
            Some(high) => (base + (high << 16 | low)) & ADDRESS,
            None if base < 0x1_0000 => (base + low) & 0xFFFF,
            None => (base + sign_extend(low)) & ADDRESS,
        })
    }

    /// An immediate: the word after the instruction, with the extension
    /// word's bits 19 to 16 if there is one. SLAU445I section 4.4.7.
    fn immediate<B: Bus>(&mut self, bus: &mut B, high: Option<u32>) -> Result<u32, Stop> {
        let low = u32::from(self.fetch(bus)?);
        Ok(high.map_or(low, |high| high << 16 | low))
    }

    /// Read an operand.
    fn load<B: Bus>(&mut self, bus: &mut B, loc: Loc, size: Size) -> Result<u32, Stop> {
        match loc {
            Loc::Reg(reg) => self.reg(reg, size),
            Loc::Const(value) => Ok(value & size.mask()),
            Loc::Mem(addr) => self.read(bus, addr, size),
        }
    }

    /// Write an operand. A constant is never written: the callers refuse
    /// one first.
    fn store<B: Bus>(&mut self, bus: &mut B, loc: Loc, size: Size, value: u32) -> Result<(), Stop> {
        match loc {
            Loc::Reg(reg) => self.set_reg(reg, size, value),
            Loc::Const(_) => unreachable!("a constant as a destination"),
            Loc::Mem(addr) => self.write(bus, addr, size, value),
        }
    }

    /// Read a source operand, then increment its register if it is @Rn+.
    fn read_source<B: Bus>(
        &mut self,
        bus: &mut B,
        source: &Source,
        size: Size,
    ) -> Result<u32, Stop> {
        let value = self.load(bus, source.loc, size)?;
        if let Some((reg, by)) = source.increment {
            let r = &mut self.st.r[usize::from(reg)];
            *r = (*r + by) & ADDRESS;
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

    /// A double-operand instruction, of the MSP430 CPU or extended but for
    /// register mode: the source, and the destination register with its Ad
    /// bit. Each has the extension word's bits 19 to 16 for it, if there is
    /// one. SLAU445I sections 4.5.1.1 and 4.5.2.3, and tables 4-10 and 4-18
    /// for the cycles.
    fn format_one<B: Bus>(
        &mut self,
        bus: &mut B,
        op: Op1,
        size: Size,
        (src, src_high): (Src, Option<u32>),
        (dst, indexed, dst_high): (u8, bool, Option<u32>),
    ) -> Result<(), Stop> {
        let source = self.source(bus, src, size, src_high)?;
        let s = self.read_source(bus, &source, size)?;
        // The destination's word comes after the source's, and an
        // autoincrement of the source is done by then: "If the same
        // register is used for source and destination, it contains the
        // incremented address for the destination access". SLAU445I section
        // 4.4.6.
        let (loc, mode) = match (indexed, dst) {
            (false, PC) => (Loc::Reg(PC), Dst::Pc),
            (false, reg) => (Loc::Reg(reg), Dst::Register),
            (true, CG2) => return Err(self.unpredictable("R3 as an indexed destination")),
            (true, reg) => (Loc::Mem(self.indexed(bus, reg, dst_high)?), Dst::Memory),
        };
        // Known before the write, which waits in the last cycle.
        self.cycles = match dst_high {
            None => format_one_cycles(source.mode, mode, op),
            Some(_) => extended_one_cycles(source.mode, mode, op, size),
        };
        self.operate(bus, op, size, s, loc, false)
    }

    /// Do a double-operand operation on the source `s` and the destination
    /// at `loc`, with the carry as 0 if `zc`.
    fn operate<B: Bus>(
        &mut self,
        bus: &mut B,
        op: Op1,
        size: Size,
        s: u32,
        loc: Loc,
        zc: bool,
    ) -> Result<(), Stop> {
        // BIC and BIS on SR, such as SETC, change only the bits of the
        // source, so V stays as undefined as it was unless they set or
        // clear it.
        let v_undefined_in_sr =
            matches!(op, Op1::Bic | Op1::Bis) && loc == Loc::Reg(SR) && !self.st.v_known;
        let d = match op.reads_dst() {
            true if v_undefined_in_sr => self.st.r[usize::from(SR)],
            true => self.load(bus, loc, size)?,
            false => 0,
        };
        let carry = self.has(flag::C) && !zc;
        let (result, flags) = match op {
            Op1::Mov => (s, None),
            Op1::Add => some(alu::add(s, d, false, size)),
            Op1::Addc => some(alu::add(s, d, carry, size)),
            Op1::Sub | Op1::Cmp => some(alu::add(!s, d, true, size)),
            Op1::Subc => some(alu::add(!s, d, carry, size)),
            Op1::Dadd => match alu::dadd(s, d, carry, size) {
                Some(done) => some(done),
                None => {
                    return Err(Stop::Fault(ComponentFault::Undefined {
                        what: "the result of DADD with a digit above 9",
                    }));
                }
            },
            Op1::Bit | Op1::And => some(alu::and(s, d, size)),
            Op1::Bic => (!s & d, None),
            Op1::Bis => (s | d, None),
            Op1::Xor => some(alu::xor(s, d, size)),
        };
        if op.writes_dst() {
            if op.sets_flags() && loc == Loc::Reg(SR) {
                return Err(
                    self.unpredictable("an instruction that sets the status bits writing SR")
                );
            }
            self.store(bus, loc, size, result)?;
            if v_undefined_in_sr {
                self.st.v_known = s & u32::from(flag::V) != 0;
            }
        }
        if let Some(flags) = flags {
            self.set_flags(flags);
        }
        Ok(())
    }

    /// A single-operand instruction, of the MSP430 CPU or extended but for
    /// register mode. `high` is the extension word's bits 19 to 16 for the
    /// operand, if there is one. SLAU445I sections 4.5.1.2 and 4.5.2.4, and
    /// tables 4-9 and 4-17 for the cycles.
    fn format_two<B: Bus>(
        &mut self,
        bus: &mut B,
        op: Op2,
        size: Size,
        operand: Src,
        high: Option<u32>,
    ) -> Result<(), Stop> {
        if op == Op2::Reti {
            return self.reti(bus);
        }
        if high.is_some() && matches!(op, Op2::Swpb | Op2::Sxt) {
            return Err(self.swpbx_or_sxtx());
        }
        let source = self.source(bus, operand, size, high)?;
        let shifts = !matches!(op, Op2::Push | Op2::Call);
        if shifts && matches!(source.loc, Loc::Const(_)) {
            return Err(self.unpredictable("RRA, RRC, SWPB or SXT on an immediate or a constant"));
        }
        // Known before the write, which waits in the last cycle.
        self.cycles = match high {
            None => format_two_cycles(op, source.mode),
            Some(_) => extended_two_cycles(op, source.mode, size),
        };
        match op {
            Op2::Push => {
                if operand.reg == SP {
                    return Err(self.unpredictable("PUSH of an operand that SP is or addresses"));
                }
                let value = self.read_source(bus, &source, size)?;
                self.push(bus, size, value)?;
            }
            Op2::Call => {
                // "16-bit dst is evaluated and stored", then the PC's bits 15
                // to 0 pushed, and the PC's bits 19 to 16 cleared. SLAU445I
                // section 4.6.2.9.
                let target = self.read_source(bus, &source, Size::Word)?;
                let pc = self.pc();
                self.push(bus, Size::Word, pc & 0xFFFF)?;
                self.st.r[usize::from(PC)] = target & !1;
            }
            _ => {
                let value = self.read_source(bus, &source, size)?;
                self.shift(bus, op, size, value, source.loc, false)?;
            }
        }
        Ok(())
    }

    /// RRC, RRA, SWPB or SXT of `value`, from `loc`, with the carry as 0 if
    /// `zc`.
    ///
    /// SWPB in a register clears its bits 19 to 16, and SXT in a register
    /// sets them with bits 15 to 8. SLAU445I sections 4.6.2.48 and
    /// 4.6.2.49.
    fn shift<B: Bus>(
        &mut self,
        bus: &mut B,
        op: Op2,
        size: Size,
        value: u32,
        loc: Loc,
        zc: bool,
    ) -> Result<(), Stop> {
        let carry = self.has(flag::C) && !zc;
        let in_register = matches!(loc, Loc::Reg(_));
        let (size, (result, flags)) = match op {
            Op2::Rrc => (size, some(alu::rrc(value, carry, size))),
            Op2::Rra => (size, some(alu::rra(value, size))),
            Op2::Swpb => {
                let swapped = (value & 0xFF) << 8 | (value >> 8 & 0xFF);
                (Size::Word, (swapped, None))
            }
            _ if in_register => (Size::Address, some(alu::sxt(value, Size::Address))),
            _ => (Size::Word, some(alu::sxt(value, Size::Word))),
        };
        if flags.is_some() && loc == Loc::Reg(SR) {
            return Err(self.unpredictable("an instruction that sets the status bits writing SR"));
        }
        self.store(bus, loc, size, result)?;
        if let Some(flags) = flags {
            self.set_flags(flags);
        }
        Ok(())
    }

    /// The fault of SWPBX and SXTX, whose cycles SLAU445I does not give.
    fn swpbx_or_sxtx(&self) -> Stop {
        self.unsupported("SWPBX or SXTX, whose cycles SLAU445I table 4-17 does not give")
    }

    /// A fault for an instruction that the core does not model, at the
    /// instruction in progress.
    fn unsupported(&self, what: &'static str) -> Stop {
        Stop::Fault(ComponentFault::Unsupported { pc: self.start_pc(), what })
    }

    /// An extended instruction with its operands in registers, run as many
    /// times as the extension word says, with the carry as 0 if `zc`.
    ///
    /// A repeated double-operand instruction, RRCX, RRAX or RRUX takes n +
    /// 1 cycles for n times: table 4-18, note 1, and table 4-17. A double-
    /// operand instruction to the PC takes 4, and PUSHX 4, or 5 for an
    /// address-word. Neither table gives cycles for repeating those, and
    /// they fault when they repeat.
    fn repeat<B: Bus>(
        &mut self,
        bus: &mut B,
        instr: Base,
        size: Size,
        repeat: Repeat,
        zc: bool,
    ) -> Result<(), Stop> {
        let times = match repeat {
            Repeat::Times(n) => u32::from(n),
            Repeat::Register(reg) => (self.st.r[usize::from(reg)] & 0xF) + 1,
        };
        let once = |cpux: &Cpux, what| match times {
            1 => Ok(()),
            _ => Err(cpux.unsupported(what)),
        };
        match instr {
            Base::One { op, src, dst, .. } => {
                if dst == PC {
                    once(self, "a repeated instruction that writes the PC")?;
                }
                self.cycles = if dst == PC { 4 } else { times + 1 };
                for _ in 0..times {
                    let s = self.reg(src.reg, size)?;
                    self.operate(bus, op, size, s, Loc::Reg(dst), zc)?;
                }
            }
            Base::Two { op: Op2::Push, operand, .. } => {
                once(self, "a repeated PUSHX")?;
                if operand.reg == SP {
                    return Err(self.unpredictable("PUSH of an operand that SP is or addresses"));
                }
                self.cycles = if size == Size::Address { 5 } else { 4 };
                let value = self.reg(operand.reg, size)?;
                self.push(bus, size, value)?;
            }
            Base::Two { op: Op2::Swpb | Op2::Sxt, .. } => return Err(self.swpbx_or_sxtx()),
            Base::Two { op, operand, .. } => {
                if operand.reg == CG2 {
                    return Err(self.unpredictable("RRA, RRC, SWPB or SXT on a constant"));
                }
                self.cycles = times + 1;
                for _ in 0..times {
                    let value = self.reg(operand.reg, size)?;
                    self.shift(bus, op, size, value, Loc::Reg(operand.reg), zc)?;
                }
            }
            Base::Jump { .. } => unreachable!("an extension word does not extend jumps"),
        }
        Ok(())
    }

    /// RETI: pop SR, with the PC's bits 19 to 16 in its bits 15 to 12, then
    /// the PC's bits 15 to 0. SLAU445I section 4.6.2.37, and table 4-8 for
    /// its 5 cycles.
    fn reti<B: Bus>(&mut self, bus: &mut B) -> Result<(), Stop> {
        let sr = self.pop(bus, Size::Word)?;
        self.set_reg(SR, Size::Word, sr)?;
        let pc = self.pop(bus, Size::Word)?;
        self.st.r[usize::from(PC)] = ((sr >> 12) << 16 | pc) & !1;
        self.st.returned = true;
        self.cycles = 5;
        Ok(())
    }

    /// A jump: the offset, doubled and sign extended, added to the 20-bit
    /// PC, if the condition holds. Two cycles, taken or not. SLAU445I
    /// sections 4.5.1.3 and 4.5.1.5.3.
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
            let pc = self.pc().wrapping_add_signed(i32::from(offset) * 2) & ADDRESS;
            self.st.r[usize::from(PC)] = pc;
        }
        self.cycles = 2;
        Ok(())
    }

    /// The address of an operand of an address instruction or of CALLA in
    /// memory, fetching its word. x(Rn) adds the 16-bit index, sign
    /// extended, to the register's 20 bits: "Index: + 32 K", SLAU445I
    /// section 4.6.4.8.
    fn address_of<B: Bus>(&mut self, bus: &mut B, operand: Operand) -> Result<u32, Stop> {
        Ok(match operand {
            Operand::Indirect(PC) => return Err(self.cpu22()),
            Operand::Indirect(reg) | Operand::Autoincrement(reg) => {
                self.base_register(reg)?;
                self.st.r[usize::from(reg)]
            }
            Operand::Indexed(reg) => {
                self.base_register(reg)?;
                let base = self.st.r[usize::from(reg)];
                (base + sign_extend(u32::from(self.fetch(bus)?))) & ADDRESS
            }
            Operand::Absolute(high) => high << 16 | u32::from(self.fetch(bus)?),
            Operand::Register(_) | Operand::Immediate(_) | Operand::Symbolic(_) => {
                unreachable!("an operand in memory, but for CALLA EDE, which faults")
            }
        })
    }

    /// SR and R3 are no registers to address memory with in the address
    /// instructions and CALLA, whose encodings have no constant generator.
    /// SLAU445I says nothing of them there.
    fn base_register(&self, reg: u8) -> Result<(), Stop> {
        match reg {
            SR | CG2 => Err(self.unpredictable("SR or R3 as the address of MOVA or CALLA")),
            _ => Ok(()),
        }
    }

    /// The value of an address instruction's or CALLA's source: an
    /// address-word, the register incremented by 4 after @Rn+.
    fn address_source<B: Bus>(&mut self, bus: &mut B, operand: Operand) -> Result<u32, Stop> {
        match operand {
            Operand::Register(reg) => self.reg(reg, Size::Address),
            Operand::Immediate(high) => self.immediate(bus, Some(high)),
            _ => {
                let addr = self.address_of(bus, operand)?;
                let value = self.read(bus, addr, Size::Address)?;
                if let Operand::Autoincrement(reg) = operand {
                    let r = &mut self.st.r[usize::from(reg)];
                    *r = (*r + 4) & ADDRESS;
                }
                Ok(value)
            }
        }
    }

    /// MOVA, CMPA, ADDA or SUBA: 20-bit operands, and the cycles of table
    /// 4-19. SLAU445I sections 4.5.2.6 and 4.6.4.
    fn address<B: Bus>(
        &mut self,
        bus: &mut B,
        op: AddressOp,
        src: Operand,
        dst: Operand,
    ) -> Result<(), Stop> {
        let s = self.address_source(bus, src)?;
        let (mode, to) = (address_mode(src), address_dst(dst));
        self.cycles = address_cycles(op, mode, to);
        let Operand::Register(reg) = dst else {
            let addr = self.address_of(bus, dst)?;
            return self.write(bus, addr, Size::Address, s);
        };
        let d = match op {
            AddressOp::Mova => 0,
            _ => self.reg(reg, Size::Address)?,
        };
        let (result, flags) = match op {
            AddressOp::Mova => (s, None),
            AddressOp::Adda => some(alu::add(s, d, false, Size::Address)),
            AddressOp::Cmpa | AddressOp::Suba => some(alu::add(!s, d, true, Size::Address)),
        };
        if op != AddressOp::Cmpa {
            if flags.is_some() && reg == SR {
                return Err(
                    self.unpredictable("an instruction that sets the status bits writing SR")
                );
            }
            self.set_reg(reg, Size::Address, result)?;
        }
        if let Some(flags) = flags {
            self.set_flags(flags);
        }
        Ok(())
    }

    /// RRCM, RRAM, RLAM or RRUM: `n` shifts of a register, each carrying
    /// into the next. SLAU445I sections 4.6.3.22, 4.6.3.25, 4.6.3.27 and
    /// 4.6.3.29, and table 4-17 for their n cycles.
    ///
    /// RLAM leaves V undefined, section 4.6.3.22, though table 4-14 marks it
    /// as affected.
    fn rotate(&mut self, op: RotateOp, n: u8, size: Size, dst: u8) -> Result<(), Stop> {
        if dst == CG2 {
            return Err(self.unpredictable("RRCM, RRAM, RLAM or RRUM of R3"));
        }
        let mut value = self.reg(dst, size)?;
        let mut flags = None;
        for _ in 0..n {
            let carry = self.has(flag::C);
            let (shifted, set) = match op {
                RotateOp::Rrc => alu::rrc(value, carry, size),
                RotateOp::Rra => alu::rra(value, size),
                RotateOp::Rla => alu::rla(value, size),
                RotateOp::Rru => alu::rrc(value, false, size),
            };
            self.set_flag(flag::C, set.c);
            (value, flags) = (shifted, Some(set));
        }
        if dst == SR {
            return Err(self.unpredictable("an instruction that sets the status bits writing SR"));
        }
        self.set_reg(dst, size, value)?;
        if let Some(flags) = flags {
            self.set_flags(flags);
        }
        self.cycles = u32::from(n);
        Ok(())
    }

    /// PUSHM: push `n` registers, from `reg` down, each as an address-word
    /// or a word. SLAU445I section 4.6.3.19, and table 4-17 for its cycles.
    fn pushm<B: Bus>(&mut self, bus: &mut B, size: Size, n: u8, reg: u8) -> Result<(), Stop> {
        let Some(first) = (reg + 1).checked_sub(n) else {
            return Err(self.unpredictable("PUSHM of registers below R0"));
        };
        if (first..=reg).contains(&SP) {
            return Err(self.unpredictable("PUSHM of SP"));
        }
        self.cycles = pushm_cycles(size, n);
        for r in (first..=reg).rev() {
            let value = match r {
                SR => self.reg(SR, Size::Word)?,
                r => self.st.r[usize::from(r)] & size.mask(),
            };
            self.push(bus, size, value)?;
        }
        Ok(())
    }

    /// POPM: pop `n` registers, from `reg` up, each as an address-word or a
    /// word, which clears its bits 19 to 16. SLAU445I section 4.6.3.18, and
    /// table 4-17 for its cycles.
    fn popm<B: Bus>(&mut self, bus: &mut B, size: Size, n: u8, reg: u8) -> Result<(), Stop> {
        let last = reg + n - 1;
        if last > 15 {
            return Err(self.unpredictable("POPM of registers above R15"));
        }
        if (reg..=last).contains(&SP) {
            return Err(self.unpredictable("POPM of SP"));
        }
        self.cycles = pushm_cycles(size, n);
        for r in reg..=last {
            let value = self.pop(bus, size)?;
            self.set_reg(r, size, value)?;
        }
        // SLAZ664S CPU21: "When an active interrupt service request is
        // pending and the POPM instruction is used to set the Status Register
        // (SR) and initiate entry into a low power mode, the device may hang
        // up."
        let requested = self.requests.maskable | self.requests.nonmaskable != 0;
        // CPUOFF is set after the instruction only if POPM set it in SR.
        if self.has(flag::CPUOFF) && requested {
            return Err(self.unpredictable(
                "POPM of SR into a low-power mode while an interrupt is requested, which may hang \
                 the device (SLAZ664S CPU21)",
            ));
        }
        // SLAZ664S CPU46: "the last Stack Pointer increment is followed by an
        // unintended read access to the memory".
        bus.stray_read(self.st.r[usize::from(SP)])?;
        Ok(())
    }

    /// SLAZ664S CPU22: "When using the indirect addressing mode in an
    /// instruction with the Program Counter (PC) as the source operand, the
    /// instruction that follows immediately does not get executed." Where the
    /// PC goes instead it does not say.
    fn cpu22(&self) -> Stop {
        self.unpredictable(
            "@PC as a source, after which the next instruction is not executed (SLAZ664S CPU22)",
        )
    }

    /// SLAZ664S CPU40: "If the value at the memory location immediately
    /// following a jump/conditional jump instruction is 0X40h or 0X50h (where
    /// X = don't care) ... then the PC value is auto-incremented by 2 after the
    /// jump instruction is executed". Its example is 0140h, so X is bits 11
    /// to 8, those of RRCM, RRAM, RLAM and RRUM with the PC as destination.
    fn cpu40<B: Bus>(&self, bus: &B) -> Result<(), Stop> {
        let next = bus.peek(self.pc());
        if next.is_some_and(|word| matches!(word & 0xF0FF, 0x0040 | 0x0050)) {
            return Err(self.unpredictable(
                "a jump followed by a word 0X40h or 0X50h, after which the PC is corrupted \
                 (SLAZ664S CPU40)",
            ));
        }
        Ok(())
    }

    /// CALLA: evaluate the 20-bit target, push the PC's bits 19 to 16, then
    /// its bits 15 to 0, and jump. SLAU445I section 4.6.4.3, and table 4-17
    /// for its cycles.
    ///
    /// CALLA EDE is not modelled: SLAU445I counts the index from the PC, the
    /// address of the index in symbolic mode, section 4.4.3, gas from the
    /// address of CALLA, and GDB's simulator from the end of CALLA.
    fn calla<B: Bus>(&mut self, bus: &mut B, operand: Operand) -> Result<(), Stop> {
        if let Operand::Symbolic(_) = operand {
            return Err(self.unsupported(
                "CALLA EDE, whose index SLAU445I, gas and GDB's simulator count from three places",
            ));
        }
        self.cycles = match operand {
            Operand::Indexed(SP) | Operand::Indirect(_) | Operand::Autoincrement(_) => 6,
            Operand::Register(_) | Operand::Immediate(_) | Operand::Indexed(_) => 5,
            Operand::Symbolic(_) | Operand::Absolute(_) => 7,
        };
        let target = self.address_source(bus, operand)?;
        let pc = self.pc();
        self.push(bus, Size::Address, pc)?;
        self.st.r[usize::from(PC)] = target & !1;
        Ok(())
    }
}

/// A 16-bit index sign extended to 20 bits.
fn sign_extend(low: u32) -> u32 {
    (i32::from(low as u16 as i16) as u32) & ADDRESS
}

/// A result with status bits.
fn some((result, flags): (u32, Flags)) -> (u32, Option<Flags>) {
    (result, Some(flags))
}

/// The row of a source in the cycle tables: Rn, @Rn and @Rn+, #N, and
/// x(Rn), EDE and &EDE.
fn row(mode: Mode) -> usize {
    match mode {
        Mode::Register => 0,
        Mode::Indirect => 1,
        Mode::Immediate => 2,
        Mode::Indexed(_) | Mode::Absolute => 3,
    }
}

/// The column of a destination in the cycle tables: Rm, PC, and memory.
fn column(dst: Dst) -> usize {
    match dst {
        Dst::Register => 0,
        Dst::Pc => 1,
        Dst::Memory => 2,
    }
}

/// Whether the operation is one that table 4-10's note 1 and table 4-18's
/// notes 2 and 3 take cycles off: MOV, BIT and CMP.
fn mov_bit_cmp(op: Op1) -> bool {
    matches!(op, Op1::Mov | Op1::Bit | Op1::Cmp)
}

/// The cycles of a double-operand instruction of the MSP430 CPU. SLAU445I
/// table 4-10: "MOV, BIT, and CMP instructions execute in one fewer cycle"
/// to memory.
///
/// The MSP430 CPU takes fewer in places, SLAU144K table 3-16: 2 rather
/// than 3 from a register to the PC, for one.
fn format_one_cycles(src: Mode, dst: Dst, op: Op1) -> u32 {
    const CYCLES: [[u32; 3]; 4] = [[1, 3, 4], [2, 4, 5], [2, 3, 5], [3, 5, 6]];
    let fewer = dst == Dst::Memory && mov_bit_cmp(op);
    CYCLES[row(src)][column(dst)] - u32::from(fewer)
}

/// The cycles of an extended double-operand instruction, with an operand
/// in memory. SLAU445I table 4-18, and its notes: to memory, MOV, BIT and
/// CMP take one fewer for a byte or a word and two fewer for an
/// address-word, and to the PC from an immediate or from memory, MOV, ADD
/// and SUB take one fewer.
///
/// SLAU144K table 4-18, of the MSP430F2xx's CPUX, gives others: 3 rather
/// than 4 from a register to the PC, for one.
fn extended_one_cycles(src: Mode, dst: Dst, op: Op1, size: Size) -> u32 {
    const WORDS: [[u32; 3]; 4] = [[2, 4, 5], [3, 5, 6], [3, 4, 6], [4, 6, 7]];
    const ADDRESS_WORDS: [[u32; 3]; 4] = [[2, 4, 7], [4, 6, 9], [3, 4, 8], [5, 7, 10]];
    let long = size == Size::Address;
    let cycles = if long { ADDRESS_WORDS } else { WORDS }[row(src)][column(dst)];
    let fewer = match dst {
        Dst::Memory if mov_bit_cmp(op) => 1 + u32::from(long),
        Dst::Pc if row(src) >= 2 && matches!(op, Op1::Mov | Op1::Add | Op1::Sub) => 1,
        _ => 0,
    };
    cycles - fewer
}

/// The cycles of a single-operand instruction of the MSP430 CPU other than
/// RETI. SLAU445I table 4-9. RRA, RRC, SWPB and SXT have no immediate mode.
///
/// The MSP430 CPU takes others, SLAU144K table 3-15: 4 rather than 3 for
/// PUSH @Rn, for one.
fn format_two_cycles(op: Op2, mode: Mode) -> u32 {
    match (op, mode) {
        (Op2::Push, Mode::Register | Mode::Indirect | Mode::Immediate) => 3,
        (Op2::Push, _) | (Op2::Call, Mode::Register | Mode::Indirect | Mode::Immediate) => 4,
        (Op2::Call, Mode::Indexed(_)) => 5,
        (Op2::Call, Mode::Absolute) => 6,
        (_, Mode::Register) => 1,
        (_, Mode::Indirect) => 3,
        (_, Mode::Indexed(_) | Mode::Absolute) => 4,
        (_, Mode::Immediate) => unreachable!("refused as unpredictable"),
    }
}

/// The cycles of an extended single-operand instruction, PUSHX, RRCX or
/// RRAX, but for register mode. SLAU445I table 4-17. Its note 1 adds one
/// for PUSHX X(SP), which faults, as PUSH of an operand that SP addresses
/// does.
///
/// SLAU144K table 4-17 gives 6 rather than 5 for PUSHX.A #N.
fn extended_two_cycles(op: Op2, mode: Mode, size: Size) -> u32 {
    let long = size == Size::Address;
    match (op, mode) {
        (Op2::Push, Mode::Register | Mode::Immediate) => 4 + u32::from(long),
        (_, Mode::Indexed(_) | Mode::Absolute) => 5 + 2 * u32::from(long),
        (_, Mode::Indirect) => 4 + 2 * u32::from(long),
        (_, Mode::Register | Mode::Immediate) => unreachable!("register mode or refused"),
    }
}

/// The mode of an address instruction's source, as table 4-19 tells them
/// apart.
fn address_mode(operand: Operand) -> Mode {
    match operand {
        Operand::Register(_) => Mode::Register,
        Operand::Indirect(_) | Operand::Autoincrement(_) => Mode::Indirect,
        Operand::Immediate(_) => Mode::Immediate,
        Operand::Indexed(reg) => Mode::Indexed(reg),
        Operand::Symbolic(_) | Operand::Absolute(_) => Mode::Absolute,
    }
}

/// The destination of an address instruction.
fn address_dst(operand: Operand) -> Dst {
    match operand {
        Operand::Register(PC) => Dst::Pc,
        Operand::Register(_) => Dst::Register,
        _ => Dst::Memory,
    }
}

/// The cycles of an address instruction. SLAU445I table 4-19.
///
/// SLAU144K table 4-19 gives others: 2 rather than 3 for MOVA Rn,PC, for
/// one.
fn address_cycles(op: AddressOp, src: Mode, dst: Dst) -> u32 {
    // MOVA writes memory only from a register: the 0s are never used.
    const MOVA: [[u32; 3]; 4] = [[1, 3, 4], [3, 5, 0], [2, 3, 0], [4, 6, 0]];
    match op {
        AddressOp::Mova => MOVA[row(src)][column(dst)],
        _ => match (src, dst) {
            (Mode::Register, Dst::Register) => 1,
            _ => 3,
        },
    }
}

/// The cycles of PUSHM and POPM of `n` registers: 2 + n for words, and 2 +
/// 2n for address-words. SLAU445I table 4-17.
fn pushm_cycles(size: Size, n: u8) -> u32 {
    match size {
        Size::Address => 2 + 2 * u32::from(n),
        _ => 2 + u32::from(n),
    }
}
