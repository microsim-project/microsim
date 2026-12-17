//! What each instruction does.
//!
//! Each follows its operation and flags in PM0044 rev 3, section 7.4.

use microsim_core::Fault;

use crate::Bus;
use crate::cpu::{Cpu, MAIN_LEVEL, Sleep, Stop, TOP_LEVEL, flag, known};
use crate::decode::{Alu, Cond, Half, Index, Mode, Op, Prefix, Rmw, decode};

/// The bit of the sign of a byte or a word.
const SIGN8: u8 = 0x80;
const SIGN16: u16 = 0x8000;

impl Cpu {
    /// Take the interrupt the step takes, or fetch, decode and execute one
    /// instruction.
    pub(crate) fn execute<B: Bus>(&mut self, bus: &mut B) -> Result<(), Stop> {
        if let Some(irq) = self.entering() {
            return self.enter(bus, irq);
        }
        let first = self.fetch(bus)?;
        let (prefix, opcode) = match Prefix::of(first) {
            Some(prefix) => (prefix, self.fetch(bus)?),
            None => (Prefix::None, first),
        };
        let code = prefix.byte().map_or(0, |byte| u32::from(byte) << 8) | u32::from(opcode);
        let op = decode(prefix, opcode).ok_or(Stop::Illegal(code))?;
        self.cycles = op.cycles();
        self.operate(bus, op)
    }

    fn unsupported(&self, what: &'static str) -> Stop {
        Stop::Fault(Fault::Unsupported { pc: self.start_pc(), what })
    }

    /// The address of the instruction in progress.
    fn start_pc(&self) -> u32 {
        self.start_state().pc
    }

    #[expect(clippy::too_many_lines, reason = "one match over the STM8 operations")]
    fn operate<B: Bus>(&mut self, bus: &mut B, op: Op) -> Result<(), Stop> {
        match op {
            Op::Alu(alu, mode) => {
                let m = self.byte_operand(bus, mode)?;
                self.alu(alu, m);
            }
            Op::StoreA(mode) => {
                let addr = self.address(bus, mode)?;
                let a = self.st.a;
                self.write(bus, addr, a)?;
                self.set_nz8(a);
            }
            Op::Cpw(index, mode) => {
                let m = self.word_operand(bus, mode)?;
                let r = self.index(index)?;
                self.subtract16(r, m, false);
            }
            Op::Ldw(index, mode) => {
                let m = self.word_operand(bus, mode)?;
                self.set_index(index, m);
                self.set_nz16(m);
            }
            Op::Stw(index, mode) => {
                let addr = self.address(bus, mode)?;
                let r = self.index(index)?;
                self.write_word(bus, addr, r)?;
                self.set_nz16(r);
            }
            Op::Addw(index, mode) => {
                let m = self.word_operand(bus, mode)?;
                let r = self.index(index)?;
                let sum = self.add16(r, m);
                self.set_index(index, sum);
            }
            Op::Subw(index, mode) => {
                let m = self.word_operand(bus, mode)?;
                let r = self.index(index)?;
                let difference = self.subtract16(r, m, true);
                self.set_index(index, difference);
            }
            Op::AddSp => {
                let m = self.fetch(bus)?;
                self.st.sp = self.st.sp.wrapping_add(u16::from(m));
            }
            Op::SubSp => {
                let m = self.fetch(bus)?;
                self.st.sp = self.st.sp.wrapping_sub(u16::from(m));
            }
            Op::Rmw(op, mode) => self.rmw_memory(bus, op, mode)?,
            Op::RmwA(op) => {
                let a = self.st.a;
                self.st.a = self.rmw8(op, a);
            }
            Op::RmwW(op, index) => {
                let r = if op == Rmw::Clr { 0 } else { self.index(index)? };
                let result = self.rmw16(op, r);
                if op != Rmw::Tnz {
                    self.set_index(index, result);
                }
            }
            Op::Jp(mode) => {
                // The address is in the section of the PC, and 17 bits
                // long for the indexed modes. PM0044 rev 3, section 4.1.
                let target = self.address(bus, mode)?;
                self.st.pc = (self.st.pc & 0xFF_0000).wrapping_add(target) & 0xFF_FFFF;
            }
            Op::Call(mode) => {
                let target = self.address(bus, mode)?;
                let pc = self.st.pc;
                self.push_word(bus, pc as u16)?;
                self.st.pc = (pc & 0xFF_0000).wrapping_add(target) & 0xFF_FFFF;
            }
            Op::Jpf(mode) => {
                self.st.pc = self.address(bus, mode)?;
            }
            Op::Callf(mode) => {
                let target = self.address(bus, mode)?;
                let [_, ext, high, low] = self.st.pc.to_be_bytes();
                self.push(bus, low)?;
                self.push(bus, high)?;
                self.push(bus, ext)?;
                self.st.pc = target;
            }
            Op::Callr => {
                let offset = self.fetch(bus)? as i8;
                let pc = self.st.pc;
                self.push_word(bus, pc as u16)?;
                self.jump_relative(offset);
            }
            Op::Jr(cond) => {
                let offset = self.fetch(bus)? as i8;
                if self.condition(cond)? {
                    self.jump_relative(offset);
                    self.cycles += 1;
                }
            }
            Op::Ldf(mode) => {
                let addr = self.address(bus, mode)?;
                let m = self.read(bus, addr)?;
                self.st.a = m;
                self.set_nz8(m);
            }
            Op::Stf(mode) => {
                let addr = self.address(bus, mode)?;
                let a = self.st.a;
                self.write(bus, addr, a)?;
                self.set_nz8(a);
            }
            Op::MovImm => {
                let value = self.fetch(bus)?;
                let dst = self.fetch_word(bus)?;
                self.write(bus, u32::from(dst), value)?;
            }
            // The source comes first in the opcode, then the destination:
            // MOV $80,$10 is 45 10 80. PM0044 rev 3, section 7.4, gives
            // the bytes as "45 XX2 XX1", operand 2 before operand 1, and
            // SDCC's sdasstm8 4.6.0 assembles them so.
            Op::MovShort => {
                let src = self.fetch(bus)?;
                let dst = self.fetch(bus)?;
                let value = self.read(bus, u32::from(src))?;
                self.write(bus, u32::from(dst), value)?;
            }
            Op::MovLong => {
                let src = self.fetch_word(bus)?;
                let dst = self.fetch_word(bus)?;
                let value = self.read(bus, u32::from(src))?;
                self.write(bus, u32::from(dst), value)?;
            }
            Op::Btj { pos, set } => {
                let addr = self.fetch_word(bus)?;
                let offset = self.fetch(bus)? as i8;
                let bit = self.read(bus, u32::from(addr))? >> pos & 1 != 0;
                self.set_flag(flag::C, bit);
                if bit == set {
                    self.jump_relative(offset);
                    self.cycles += 1;
                }
            }
            Op::Bset(pos) => self.change_bit(bus, |m, _| m | 1 << pos)?,
            Op::Bres(pos) => self.change_bit(bus, |m, _| m & !(1 << pos))?,
            Op::Bcpl(pos) => self.change_bit(bus, |m, _| m ^ 1 << pos)?,
            Op::Bccm(pos) => self.change_bit(bus, |m, c| m & !(1 << pos) | u8::from(c) << pos)?,
            Op::LdFrom(half) => {
                self.st.a = self.half(half)?;
            }
            Op::LdTo(half) => {
                let a = self.st.a;
                self.set_half(half, a);
            }
            Op::LdwRegs(dst) => {
                let value = self.index(dst.other())?;
                self.set_index(dst, value);
            }
            Op::LdwToSp(index) => {
                self.st.sp = self.index(index)?;
            }
            Op::LdwFromSp(index) => {
                let sp = self.st.sp;
                self.set_index(index, sp);
            }
            Op::ExgA(index) => {
                let half = if index == Index::X { Half::Xl } else { Half::Yl };
                let low = self.half(half)?;
                let a = self.st.a;
                self.set_half(half, a);
                self.st.a = low;
            }
            Op::ExgMem => {
                let addr = u32::from(self.fetch_word(bus)?);
                let m = self.read(bus, addr)?;
                let a = self.st.a;
                self.write(bus, addr, a)?;
                self.st.a = m;
            }
            Op::Exgw => {
                let (x, y) = (self.index(Index::X)?, self.index(Index::Y)?);
                self.set_index(Index::X, y);
                self.set_index(Index::Y, x);
            }
            Op::Mul(index) => {
                let half = if index == Index::X { Half::Xl } else { Half::Yl };
                let low = self.half(half)?;
                self.set_index(index, u16::from(low) * u16::from(self.st.a));
                self.set_flag(flag::H, false);
                self.set_flag(flag::C, false);
            }
            Op::Div(index) => {
                let dividend = self.index(index)?;
                let divisor = self.st.a;
                self.set_flag(flag::V, false);
                self.set_flag(flag::H, false);
                self.set_flag(flag::N, false);
                if divisor == 0 {
                    // "The register values are unchanged in the case of a
                    // division by zero", and C is set. PM0044 rev 3,
                    // section 7.4, DIV.
                    // TODO: PM0044 gives Z from the quotient, which a
                    // division by zero has none of. This takes the
                    // dividend, which the register still holds. Check on
                    // an STM8S.
                    self.set_flag(flag::Z, dividend == 0);
                    self.set_flag(flag::C, true);
                } else {
                    let quotient = dividend / u16::from(divisor);
                    self.st.a = (dividend % u16::from(divisor)) as u8;
                    self.set_index(index, quotient);
                    self.set_flag(flag::Z, quotient == 0);
                    self.set_flag(flag::C, false);
                }
            }
            Op::Divw => {
                let dividend = self.index(Index::X)?;
                let divisor = self.index(Index::Y)?;
                self.set_flag(flag::V, false);
                self.set_flag(flag::H, false);
                self.set_flag(flag::N, false);
                if let Some(quotient) = dividend.checked_div(divisor) {
                    self.set_index(Index::X, quotient);
                    self.set_index(Index::Y, dividend % divisor);
                    self.set_flag(flag::Z, quotient == 0);
                    self.set_flag(flag::C, false);
                } else {
                    // "The quotient and remainder values are indeterminate
                    // in the case of a division by zero", and C is set.
                    // PM0044 rev 3, section 7.4, DIVW.
                    // TODO: Z, as for DIV. Check on an STM8S.
                    self.set_flag(flag::Z, dividend == 0);
                    self.set_flag(flag::C, true);
                    self.forget_indexes();
                }
            }
            Op::Rrwa(index) => {
                // A goes to the high byte, the high byte to the low byte,
                // and the low byte to A.
                let [high, low] = self.index(index)?.to_be_bytes();
                let value = u16::from_be_bytes([self.st.a, high]);
                self.st.a = low;
                self.set_index(index, value);
                self.set_nz16(value);
            }
            Op::Rlwa(index) => {
                // The high byte goes to A, the low byte to the high byte,
                // and A to the low byte.
                let [high, low] = self.index(index)?.to_be_bytes();
                let value = u16::from_be_bytes([low, self.st.a]);
                self.st.a = high;
                self.set_index(index, value);
                self.set_nz16(value);
            }
            Op::PushA => {
                let a = self.st.a;
                self.push(bus, a)?;
            }
            Op::PushCc => {
                let cc = self.st.cc;
                self.push(bus, cc)?;
            }
            Op::PushImm => {
                let value = self.fetch(bus)?;
                self.push(bus, value)?;
            }
            Op::PushMem => {
                let addr = self.fetch_word(bus)?;
                let value = self.read(bus, u32::from(addr))?;
                self.push(bus, value)?;
            }
            Op::PopA => {
                self.st.a = self.pop(bus)?;
            }
            Op::PopCc => {
                let cc = self.pop(bus)?;
                self.set_cc(cc);
            }
            Op::PopMem => {
                let addr = self.fetch_word(bus)?;
                let value = self.pop(bus)?;
                self.write(bus, u32::from(addr), value)?;
            }
            Op::Pushw(index) => {
                let value = self.index(index)?;
                self.push_word(bus, value)?;
            }
            Op::Popw(index) => {
                let value = self.pop_word(bus)?;
                self.set_index(index, value);
            }
            Op::Ret => {
                // PCE stays: RET returns within the section.
                let pc = self.pop_word(bus)?;
                self.st.pc = self.st.pc & 0xFF_0000 | u32::from(pc);
            }
            // RETF's description says it restores CC too, but its
            // operation pops only PCE, PCH and PCL, and it changes no
            // flag. PM0044 rev 3, section 7.4, RETF.
            Op::Retf => {
                let ext = self.pop(bus)?;
                let pc = self.pop_word(bus)?;
                self.st.pc = u32::from(ext) << 16 | u32::from(pc);
            }
            Op::Iret => self.iret(bus)?,
            Op::Int => {
                self.st.pc = self.fetch_ext(bus)?;
            }
            Op::Trap => {
                // TRAP cannot be masked, and sets I1 and I0. PM0044 rev 3,
                // section 7.4, TRAP.
                self.push_context(bus)?;
                self.set_level(TOP_LEVEL);
                self.st.pc = self.vector(1);
            }
            // BREAK "equals a NOP when the debugger is not connected".
            // Its flags in PM0044 rev 3, section 7.4, are those of SIM,
            // which its description does not mention: a copying slip.
            Op::Break | Op::Nop => {}
            Op::Ccf => {
                let c = self.has(flag::C);
                self.set_flag(flag::C, !c);
            }
            Op::Rcf => self.set_flag(flag::C, false),
            Op::Scf => self.set_flag(flag::C, true),
            Op::Rvf => self.set_flag(flag::V, false),
            // Level 0: I1 set and I0 clear. PM0044 rev 3, section 7.4, RIM.
            Op::Rim => {
                self.set_flag(flag::I1, true);
                self.set_flag(flag::I0, false);
            }
            Op::Sim => {
                self.set_flag(flag::I1, true);
                self.set_flag(flag::I0, true);
            }
            Op::Halt => self.sleep(bus, Sleep::Halt)?,
            Op::Wfi => self.sleep(bus, Sleep::Wait)?,
            // WFE waits for an event from a peripheral, PM0044 rev 3,
            // section 7.4. RM0016 rev 14 names none for the STM8S.
            Op::Wfe => return Err(self.unsupported("WFE")),
        }
        Ok(())
    }

    // ---- operands ----

    /// Fetch the operand bytes of `mode` and work out the address they
    /// give, reading a pointer where the mode has one. Not for an
    /// immediate.
    fn address<B: Bus>(&mut self, bus: &mut B, mode: Mode) -> Result<u32, Stop> {
        Ok(match mode {
            Mode::Imm => unreachable!("an immediate has no address"),
            Mode::Short => u32::from(self.fetch(bus)?),
            Mode::Long => u32::from(self.fetch_word(bus)?),
            Mode::Ext => self.fetch_ext(bus)?,
            Mode::Idx(index) => u32::from(self.index(index)?),
            Mode::IdxShort(index) => {
                let offset = self.fetch(bus)?;
                u32::from(self.index(index)?) + u32::from(offset)
            }
            Mode::IdxLong(index) => {
                let offset = self.fetch_word(bus)?;
                u32::from(self.index(index)?) + u32::from(offset)
            }
            Mode::IdxExt(index) => {
                let offset = self.fetch_ext(bus)?;
                (u32::from(self.index(index)?) + offset) & 0xFF_FFFF
            }
            Mode::Sp => u32::from(self.st.sp) + u32::from(self.fetch(bus)?),
            Mode::PtrShort => {
                let pointer = self.fetch(bus)?;
                u32::from(self.read_word(bus, u32::from(pointer))?)
            }
            Mode::PtrLong => {
                let pointer = self.fetch_word(bus)?;
                u32::from(self.read_word(bus, u32::from(pointer))?)
            }
            Mode::PtrShortIdx(index) => {
                let pointer = self.fetch(bus)?;
                let base = self.read_word(bus, u32::from(pointer))?;
                u32::from(base) + u32::from(self.index(index)?)
            }
            Mode::PtrLongIdx(index) => {
                let pointer = self.fetch_word(bus)?;
                let base = self.read_word(bus, u32::from(pointer))?;
                u32::from(base) + u32::from(self.index(index)?)
            }
            Mode::PtrExt => {
                let pointer = self.fetch_word(bus)?;
                self.read_ext(bus, u32::from(pointer))?
            }
            Mode::PtrExtIdx(index) => {
                let pointer = self.fetch_word(bus)?;
                let base = self.read_ext(bus, u32::from(pointer))?;
                (base + u32::from(self.index(index)?)) & 0xFF_FFFF
            }
        })
    }

    /// Read a 24-bit address at `addr`, the most significant byte first.
    fn read_ext<B: Bus>(&mut self, bus: &mut B, addr: u32) -> Result<u32, Stop> {
        let ext = self.read(bus, addr)?;
        let word = self.read_word(bus, addr + 1)?;
        Ok(u32::from(ext) << 16 | u32::from(word))
    }

    /// A byte: the immediate, or the byte at the mode's address.
    fn byte_operand<B: Bus>(&mut self, bus: &mut B, mode: Mode) -> Result<u8, Stop> {
        if mode == Mode::Imm {
            return self.fetch(bus);
        }
        let addr = self.address(bus, mode)?;
        self.read(bus, addr)
    }

    /// A word: the immediate, or the word at the mode's address.
    fn word_operand<B: Bus>(&mut self, bus: &mut B, mode: Mode) -> Result<u16, Stop> {
        if mode == Mode::Imm {
            return self.fetch_word(bus);
        }
        let addr = self.address(bus, mode)?;
        self.read_word(bus, addr)
    }

    /// Add a signed offset to the PC, across sections.
    fn jump_relative(&mut self, offset: i8) {
        self.st.pc = self.st.pc.wrapping_add_signed(i32::from(offset)) & 0xFF_FFFF;
    }

    // ---- registers ----

    /// A byte of X or Y.
    fn half(&self, half: Half) -> Result<u8, Stop> {
        let (bit, value) = match half {
            Half::Xh => (known::XH, self.st.x >> 8),
            Half::Xl => (known::XL, self.st.x),
            Half::Yh => (known::YH, self.st.y >> 8),
            Half::Yl => (known::YL, self.st.y),
        };
        self.check_known(bit, "an index register's byte after DIVW by zero")?;
        Ok(value as u8)
    }

    /// Set a byte of X or Y. The other byte stays as it is. PM0044 rev 3,
    /// section 7.4, LD.
    fn set_half(&mut self, half: Half, value: u8) {
        let value = u16::from(value);
        match half {
            Half::Xh => self.st.x = self.st.x & 0x00FF | value << 8,
            Half::Xl => self.st.x = self.st.x & 0xFF00 | value,
            Half::Yh => self.st.y = self.st.y & 0x00FF | value << 8,
            Half::Yl => self.st.y = self.st.y & 0xFF00 | value,
        }
        self.learn(match half {
            Half::Xh => known::XH,
            Half::Xl => known::XL,
            Half::Yh => known::YH,
            Half::Yl => known::YL,
        });
    }

    // ---- flags ----

    fn set_nz8(&mut self, value: u8) {
        self.set_flag(flag::N, value & SIGN8 != 0);
        self.set_flag(flag::Z, value == 0);
    }

    fn set_nz16(&mut self, value: u16) {
        self.set_flag(flag::N, value & SIGN16 != 0);
        self.set_flag(flag::Z, value == 0);
    }

    /// Whether a relative jump's condition holds.
    fn condition(&self, cond: Cond) -> Result<bool, Stop> {
        let (n, z, v, c, h) = (
            self.has(flag::N),
            self.has(flag::Z),
            self.has(flag::V),
            self.has(flag::C),
            self.has(flag::H),
        );
        // Level 3, which JRM tests, is I1 and I0 both set. RM0016 rev 14,
        // table 11. PM0044 rev 3 writes the condition as "I=1".
        let level3 = self.has(flag::I1) && self.has(flag::I0);
        Ok(match cond {
            Cond::True => true,
            Cond::False => false,
            Cond::Ugt => !c && !z,
            Cond::Ule => c || z,
            Cond::Nc => !c,
            Cond::C => c,
            Cond::Ne => !z,
            Cond::Eq => z,
            Cond::Nv => !v,
            Cond::V => v,
            Cond::Pl => !n,
            Cond::Mi => n,
            Cond::Sgt => !(z || (n ^ v)),
            Cond::Sle => z || (n ^ v),
            Cond::Sge => !(n ^ v),
            Cond::Slt => n ^ v,
            Cond::Nh => !h,
            Cond::H => h,
            Cond::Nm => !level3,
            Cond::M => level3,
            // PM0044 lists them, but neither it nor RM0016 says what
            // drives the interrupt line they test on an STM8S.
            Cond::Il | Cond::Ih => return Err(self.unsupported("JRIL and JRIH")),
        })
    }

    // ---- arithmetic ----

    /// An operation on A with the byte `m`.
    fn alu(&mut self, alu: Alu, m: u8) {
        let a = self.st.a;
        match alu {
            Alu::Add | Alu::Adc => {
                let carry = alu == Alu::Adc && self.has(flag::C);
                self.st.a = self.add8(a, m, carry);
            }
            Alu::Sub | Alu::Sbc | Alu::Cp => {
                let borrow = alu == Alu::Sbc && self.has(flag::C);
                let difference = self.subtract8(a, m, borrow);
                if alu != Alu::Cp {
                    self.st.a = difference;
                }
            }
            Alu::And | Alu::Bcp => {
                let result = a & m;
                self.set_nz8(result);
                if alu == Alu::And {
                    self.st.a = result;
                }
            }
            Alu::Or => {
                self.st.a = a | m;
                self.set_nz8(a | m);
            }
            Alu::Xor => {
                self.st.a = a ^ m;
                self.set_nz8(a ^ m);
            }
            Alu::Ld => {
                self.st.a = m;
                self.set_nz8(m);
            }
        }
    }

    /// `a + m + carry`, with V, H, N, Z and C. PM0044 rev 3, section 7.4,
    /// ADD and ADC.
    fn add8(&mut self, a: u8, m: u8, carry: bool) -> u8 {
        let sum = u16::from(a) + u16::from(m) + u16::from(carry);
        let r = sum as u8;
        self.set_flag(flag::V, (a ^ r) & (m ^ r) & SIGN8 != 0);
        self.set_flag(flag::H, (a & 0xF) + (m & 0xF) + u8::from(carry) > 0xF);
        self.set_flag(flag::C, sum > 0xFF);
        self.set_nz8(r);
        r
    }

    /// `a - m - borrow`, with V, N, Z and C, which is the borrow. H stays.
    /// PM0044 rev 3, section 7.4, SUB, SBC and CP.
    fn subtract8(&mut self, a: u8, m: u8, borrow: bool) -> u8 {
        let r = a.wrapping_sub(m).wrapping_sub(u8::from(borrow));
        self.set_flag(flag::V, (a ^ m) & (a ^ r) & SIGN8 != 0);
        self.set_flag(flag::C, u16::from(a) < u16::from(m) + u16::from(borrow));
        self.set_nz8(r);
        r
    }

    /// `r + m`, with V, H from bit 7, N, Z and C. PM0044 rev 3, section
    /// 7.4, ADDW.
    fn add16(&mut self, r: u16, m: u16) -> u16 {
        let (sum, carry) = r.overflowing_add(m);
        self.set_flag(flag::V, (r ^ sum) & (m ^ sum) & SIGN16 != 0);
        self.set_flag(flag::H, (r & 0xFF) + (m & 0xFF) > 0xFF);
        self.set_flag(flag::C, carry);
        self.set_nz16(sum);
        sum
    }

    /// `r - m`, with V, N, Z and C, which is the borrow, and H from bit 7
    /// for SUBW but not for CPW. PM0044 rev 3, section 7.4, SUBW and CPW.
    fn subtract16(&mut self, r: u16, m: u16, half: bool) -> u16 {
        let (difference, borrow) = r.overflowing_sub(m);
        self.set_flag(flag::V, (r ^ m) & (r ^ difference) & SIGN16 != 0);
        if half {
            self.set_flag(flag::H, r & 0xFF < m & 0xFF);
        }
        self.set_flag(flag::C, borrow);
        self.set_nz16(difference);
        difference
    }

    /// A read-modify-write operation on the byte at the mode's address.
    ///
    /// TNZ reads without writing. CLR writes without reading, as it needs
    /// no value, which PM0044 does not say.
    // TODO: check on an STM8S whether CLR reads its operand, which a
    // peripheral's register would notice.
    fn rmw_memory<B: Bus>(&mut self, bus: &mut B, op: Rmw, mode: Mode) -> Result<(), Stop> {
        let addr = self.address(bus, mode)?;
        let m = if op == Rmw::Clr { 0 } else { self.read(bus, addr)? };
        let result = self.rmw8(op, m);
        if op != Rmw::Tnz {
            self.write(bus, addr, result)?;
        }
        Ok(())
    }

    /// A read-modify-write operation on the byte `m`: its result, and its
    /// flags. PM0044 rev 3, section 7.4.
    fn rmw8(&mut self, op: Rmw, m: u8) -> u8 {
        let c = self.has(flag::C);
        let result = match op {
            Rmw::Neg => {
                let r = m.wrapping_neg();
                self.set_flag(flag::V, m == SIGN8);
                self.set_flag(flag::C, r != 0);
                r
            }
            Rmw::Cpl => {
                self.set_flag(flag::C, true);
                !m
            }
            Rmw::Srl => {
                self.set_flag(flag::C, m & 1 != 0);
                m >> 1
            }
            Rmw::Sra => {
                self.set_flag(flag::C, m & 1 != 0);
                m >> 1 | m & SIGN8
            }
            Rmw::Rrc => {
                self.set_flag(flag::C, m & 1 != 0);
                m >> 1 | u8::from(c) << 7
            }
            Rmw::Sll => {
                self.set_flag(flag::C, m & SIGN8 != 0);
                m << 1
            }
            Rmw::Rlc => {
                self.set_flag(flag::C, m & SIGN8 != 0);
                m << 1 | u8::from(c)
            }
            Rmw::Dec => {
                self.set_flag(flag::V, m == SIGN8);
                m.wrapping_sub(1)
            }
            Rmw::Inc => {
                self.set_flag(flag::V, m == SIGN8 - 1);
                m.wrapping_add(1)
            }
            Rmw::Tnz => m,
            Rmw::Swap => m.rotate_left(4),
            Rmw::Clr => 0,
        };
        self.set_nz8(result);
        result
    }

    /// The same operation on the word `m` of an index register: NEGW,
    /// CPLW and the like. PM0044 rev 3, section 7.4.
    fn rmw16(&mut self, op: Rmw, m: u16) -> u16 {
        let c = self.has(flag::C);
        let result = match op {
            Rmw::Neg => {
                let r = m.wrapping_neg();
                self.set_flag(flag::V, m == SIGN16);
                self.set_flag(flag::C, r != 0);
                r
            }
            Rmw::Cpl => {
                self.set_flag(flag::C, true);
                !m
            }
            Rmw::Srl => {
                self.set_flag(flag::C, m & 1 != 0);
                m >> 1
            }
            Rmw::Sra => {
                self.set_flag(flag::C, m & 1 != 0);
                m >> 1 | m & SIGN16
            }
            Rmw::Rrc => {
                self.set_flag(flag::C, m & 1 != 0);
                m >> 1 | u16::from(c) << 15
            }
            Rmw::Sll => {
                self.set_flag(flag::C, m & SIGN16 != 0);
                m << 1
            }
            Rmw::Rlc => {
                self.set_flag(flag::C, m & SIGN16 != 0);
                m << 1 | u16::from(c)
            }
            Rmw::Dec => {
                self.set_flag(flag::V, m == SIGN16);
                m.wrapping_sub(1)
            }
            Rmw::Inc => {
                self.set_flag(flag::V, m == SIGN16 - 1);
                m.wrapping_add(1)
            }
            Rmw::Tnz => m,
            Rmw::Swap => m.rotate_left(8),
            Rmw::Clr => 0,
        };
        self.set_nz16(result);
        result
    }

    /// BSET, BRES, BCPL and BCCM: read the byte at a long address, change
    /// it with `change`, given the byte and C, and write it back.
    fn change_bit<B: Bus>(
        &mut self,
        bus: &mut B,
        change: impl Fn(u8, bool) -> u8,
    ) -> Result<(), Stop> {
        let addr = u32::from(self.fetch_word(bus)?);
        let m = self.read(bus, addr)?;
        let c = self.has(flag::C);
        self.write(bus, addr, change(m, c))
    }

    // ---- interrupts ----

    /// Push the PC, Y, X, A and CC, as TRAP and an interrupt do: PCL,
    /// PCH, PCE, YL, YH, XL, XH, A and CC, in that order. PM0044 rev 3,
    /// section 3.2, figure 2, and section 7.4, TRAP.
    ///
    /// X and Y are pushed as they are, defined or not.
    // TODO: carry undefined X and Y through the stack, so that IRET
    // restores them undefined.
    pub(crate) fn push_context<B: Bus>(&mut self, bus: &mut B) -> Result<(), Stop> {
        let [_, ext, high, low] = self.st.pc.to_be_bytes();
        let (x, y, a, cc) = (self.st.x, self.st.y, self.st.a, self.st.cc);
        self.push(bus, low)?;
        self.push(bus, high)?;
        self.push(bus, ext)?;
        self.push_word(bus, y)?;
        self.push_word(bus, x)?;
        self.push(bus, a)?;
        self.push(bus, cc)
    }

    /// Take the interrupt of `irq`: push the context, unless WFI or HALT
    /// did, set the interrupt's level, and go to its vector. RM0016 rev 14,
    /// section 6.2, and PM0044 rev 3, section 3.2.
    fn enter<B: Bus>(&mut self, bus: &mut B, irq: u32) -> Result<(), Stop> {
        match self.st.sleep.take() {
            Some(sleep) => {
                self.cycles = 0;
                self.st.woken = Some((self.st.sp, sleep));
            }
            None => {
                self.cycles = 9;
                self.push_context(bus)?;
            }
        }
        self.set_level(self.priority(irq));
        self.st.pc = self.vector(irq + 2);
        Ok(())
    }

    /// WFI and HALT: set level 0, save the context, and sleep. PM0044 rev
    /// 3, sections 3.2 and 7.4, WFI and HALT.
    fn sleep<B: Bus>(&mut self, bus: &mut B, sleep: Sleep) -> Result<(), Stop> {
        self.set_level(MAIN_LEVEL);
        self.push_context(bus)?;
        self.st.sleep = Some(sleep);
        Ok(())
    }

    /// IRET: pop CC, A, XH, XL, YH, YL, PCE, PCH and PCL. PM0044 rev 3,
    /// section 7.4, IRET.
    ///
    /// From the interrupt that woke the core, with AL set, go back to
    /// sleep instead, and leave the context on the stack for the next
    /// interrupt. RM0016 rev 14, section 1.3.3.
    fn iret<B: Bus>(&mut self, bus: &mut B) -> Result<(), Stop> {
        let sp = self.st.sp;
        let woke = self.st.woken.filter(|&(at, _)| at == sp).map(|(_, sleep)| sleep);
        if self.al() {
            let Some(sleep) = woke else {
                return Err(self.unsupported(
                    "IRET with CFG_GCR.AL set, from an interrupt that did not wake the core",
                ));
            };
            // Back as WFI and HALT leave it, to take the next interrupt.
            self.set_level(MAIN_LEVEL);
            self.st.woken = None;
            self.st.sleep = Some(sleep);
            return Ok(());
        }
        if woke.is_some() {
            self.st.woken = None;
        }
        let cc = self.pop(bus)?;
        self.set_cc(cc);
        self.st.a = self.pop(bus)?;
        let x = self.pop_word(bus)?;
        self.set_index(Index::X, x);
        let y = self.pop_word(bus)?;
        self.set_index(Index::Y, y);
        let ext = self.pop(bus)?;
        let pc = self.pop_word(bus)?;
        self.st.pc = u32::from(ext) << 16 | u32::from(pc);
        Ok(())
    }
}
