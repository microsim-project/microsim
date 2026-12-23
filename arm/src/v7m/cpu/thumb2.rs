//! The 32-bit data-processing instructions, with immediates and with
//! registers, multiplication and division, and the wide branches (DDI
//! 0403E.e A5.3.1 to A5.3.4 and A5.3.11 to A5.3.17).
//!
//! Each takes one cycle, multiplications included, a division 2 to 12,
//! and a taken branch 1+P (100166 0001-04 table 3-1).

use super::{Cpu, Cycles, Exec, PC, REFILL, SP, Trap};
use crate::alu::{add_with_carry, condition, flag, sign_extend};
use crate::v7m::scs::Fault;

/// The cycles of SDIV and UDIV: "2 to 12", and the division "terminate[s]
/// when the divide calculation completes, with the number of cycles required
/// dependent on the values of the input operands" (100166 0001-04 table
/// 3-1).
///
/// On a revision Y STM32F303RET6, 2 if either operand is 0. Otherwise the
/// quotient has at most `bits` = clz(divisor) - clz(dividend) + 1 bits, up to
/// 32, and the division takes 3 if that is 0 or less, else 4 and a cycle for
/// each 4 bits. SDIV sizes the magnitude of the dividend, but the ones'
/// complement of a negative divisor.
fn divide_cycles(signed: bool, dividend: u32, divisor: u32) -> Cycles {
    if dividend == 0 || divisor == 0 {
        return 2;
    }
    let (dividend, divisor) = match signed {
        true if (divisor as i32) < 0 => ((dividend as i32).unsigned_abs(), !divisor),
        true => ((dividend as i32).unsigned_abs(), divisor),
        false => (dividend, divisor),
    };
    let bits = (divisor.leading_zeros() as i32 - dividend.leading_zeros() as i32 + 1).min(32);
    if bits <= 0 { 3 } else { 4 + (bits as Cycles).div_ceil(4) }
}

/// The Q flag of APSR, set by saturation (DDI 0403E.e A2.3.2).
pub(super) const Q: u32 = 1 << 27;

/// The constant of a modified immediate, and its carry out
/// (ThumbExpandImm_C, DDI 0403E.e A5.3.2). `None` where the constant is
/// UNPREDICTABLE: a replicated pattern of zero.
fn thumb_expand_imm_c(imm12: u32, carry_in: bool) -> Option<(u32, bool)> {
    let byte = imm12 & 0xFF;
    if imm12 >> 10 == 0 {
        let value = match imm12 >> 8 & 3 {
            0 => byte,
            _ if byte == 0 => return None,
            1 => byte << 16 | byte,
            2 => byte << 24 | byte << 8,
            _ => byte * 0x0101_0101,
        };
        return Some((value, carry_in));
    }
    let value = (0x80 | imm12 & 0x7F).rotate_right(imm12 >> 7);
    Some((value, value >> 31 != 0))
}

/// A shift by an immediate and its carry out: DecodeImmShift() then
/// Shift_C() (DDI 0403E.e A7.4.2). `kind` is LSL, LSR, ASR or ROR, and ROR
/// by 0 is RRX.
pub(super) fn shift_by_immediate_c(value: u32, kind: u32, imm5: u32, carry: bool) -> (u32, bool) {
    let sign = value >> 31 != 0;
    match (kind, imm5) {
        (0, 0) => (value, carry),
        (0, n) => (value << n, value >> (32 - n) & 1 != 0),
        // LSR and ASR by 0 shift by 32.
        (1, 0) => (0, sign),
        (1, n) => (value >> n, value >> (n - 1) & 1 != 0),
        (2, 0) => (((value as i32) >> 31) as u32, sign),
        (2, n) => (((value as i32) >> n) as u32, ((value as i32) >> (n - 1)) & 1 != 0),
        (_, 0) => (u32::from(carry) << 31 | value >> 1, value & 1 != 0),
        (_, n) => {
            let result = value.rotate_right(n);
            (result, result >> 31 != 0)
        }
    }
}

/// A shift by the bottom byte of a register, and its carry out: Shift_C()
/// (DDI 0403E.e A7.4.2), which shifts by up to 255.
fn shift_by_register_c(value: u32, kind: u32, amount: u32, carry: bool) -> (u32, bool) {
    let sign = value >> 31 != 0;
    match (kind, amount) {
        (_, 0) => (value, carry),
        (0, 1..=31) => (value << amount, value >> (32 - amount) & 1 != 0),
        (0, 32) => (0, value & 1 != 0),
        (1, 1..=31) => (value >> amount, value >> (amount - 1) & 1 != 0),
        (1, 32) => (0, sign),
        (0 | 1, _) => (0, false),
        (2, 1..=31) => {
            (((value as i32) >> amount) as u32, ((value as i32) >> (amount - 1)) & 1 != 0)
        }
        (2, _) => (((value as i32) >> 31) as u32, sign),
        _ => {
            let result = value.rotate_right(amount % 32);
            (result, result >> 31 != 0)
        }
    }
}

/// The fields of a 32-bit data-processing instruction.
struct Fields {
    /// Bits [8:4] of the first halfword: the operation, with S in bit 0.
    op: u32,
    n: usize,
    d: usize,
    /// i:imm3:imm8.
    imm12: u32,
}

impl Fields {
    fn of(op1: u32, op2: u32) -> Fields {
        Fields {
            op: op1 >> 4 & 0x1F,
            n: (op1 & 0xF) as usize,
            d: (op2 >> 8 & 0xF) as usize,
            imm12: (op1 >> 10 & 1) << 11 | (op2 >> 12 & 7) << 8 | op2 & 0xFF,
        }
    }

    fn setflags(&self) -> bool {
        self.op & 1 != 0
    }
}

/// Whether register `r` is SP or PC, which most encodings do not allow
/// (DDI 0403E.e A5.1.2 and A5.1.3).
pub(super) fn sp_or_pc(r: usize) -> bool {
    r == SP || r == PC
}

impl Cpu {
    /// Data processing with a modified immediate (DDI 0403E.e A5.3.1 table
    /// A5-10).
    pub(super) fn modified_immediate(&mut self, op1: u32, op2: u32) -> Exec {
        let f = Fields::of(op1, op2);
        let (n, d, setflags) = (f.n, f.d, f.setflags());
        let Some((imm, carry)) = thumb_expand_imm_c(f.imm12, self.flag(flag::C)) else {
            return Err(self.unpredictable("a modified immediate that replicates zero"));
        };
        // Rd 1111 with S set is the form that only sets the flags: TST, TEQ,
        // CMN and CMP.
        let test = d == PC && setflags;
        let bad = match f.op >> 1 {
            // AND and EOR, TST and TEQ.
            0b0000 | 0b0100 if test => sp_or_pc(n),
            0b0000 | 0b0100 => d == SP || d == PC || sp_or_pc(n),
            // BIC, ADC, SBC and RSB.
            0b0001 | 0b1010 | 0b1011 | 0b1110 => sp_or_pc(d) || sp_or_pc(n),
            // MOV and MVN.
            0b0010 | 0b0011 if n == PC => sp_or_pc(d),
            // ORR and ORN.
            0b0010 | 0b0011 => sp_or_pc(d) || n == SP,
            // CMN and CMP.
            0b1000 | 0b1101 if test => n == PC,
            // ADD and SUB to or from SP.
            0b1000 | 0b1101 if n == SP => d == PC,
            0b1000 | 0b1101 => d == SP || d == PC || n == PC,
            _ => return Err(self.undefined()),
        };
        if bad {
            return Err(self.unpredictable("SP or PC where 32-bit data processing forbids it"));
        }
        let x = self.reg(n);
        let logical = |cpu: &mut Cpu, result: u32| {
            if !test {
                cpu.set_reg(d, result);
            }
            if setflags {
                cpu.set_nz(result);
                cpu.set_flag(flag::C, carry);
            }
        };
        let c = self.flag(flag::C);
        match f.op >> 1 {
            0b0000 => logical(self, x & imm),
            0b0001 => logical(self, x & !imm),
            0b0010 if n == PC => logical(self, imm),
            0b0010 => logical(self, x | imm),
            0b0011 if n == PC => logical(self, !imm),
            0b0011 => logical(self, x | !imm),
            0b0100 => logical(self, x ^ imm),
            op => {
                let (result, c, v) = match op {
                    0b1000 => add_with_carry(x, imm, false),
                    0b1010 => add_with_carry(x, imm, c),
                    0b1011 => add_with_carry(x, !imm, c),
                    0b1101 => add_with_carry(x, !imm, true),
                    _ => add_with_carry(!x, imm, true),
                };
                if !test {
                    self.set_reg(d, result);
                }
                if setflags {
                    self.set_nzcv(result, c, v);
                }
            }
        }
        Ok(1)
    }

    /// Data processing with a plain binary immediate (DDI 0403E.e A5.3.3
    /// table A5-12).
    pub(super) fn plain_immediate(&mut self, op1: u32, op2: u32) -> Exec {
        let f = Fields::of(op1, op2);
        let (n, d) = (f.n, f.d);
        match f.op {
            // ADDW and SUBW, ADR, and ADD and SUB to or from SP.
            0b00000 | 0b01010 => {
                let bad = match n {
                    SP => d == PC,
                    _ => sp_or_pc(d),
                };
                if bad {
                    return Err(self.unpredictable("ADDW or SUBW with SP or PC"));
                }
                // ADR takes the PC word-aligned (A7.7.7).
                let base = if n == PC { self.reg(PC) & !3 } else { self.reg(n) };
                let result =
                    if f.op == 0 { base.wrapping_add(f.imm12) } else { base.wrapping_sub(f.imm12) };
                self.set_reg(d, result);
            }
            // MOVW and MOVT.
            0b00100 | 0b01100 => {
                if sp_or_pc(d) {
                    return Err(self.unpredictable("MOVW or MOVT with SP or PC"));
                }
                let imm16 = (n as u32) << 12 | f.imm12;
                self.set_reg(
                    d,
                    if f.op == 0b00100 { imm16 } else { imm16 << 16 | self.r[d] & 0xFFFF },
                );
            }
            _ => return self.bit_field_or_saturate(op1, op2, &f),
        }
        Ok(1)
    }

    /// SSAT, USAT, SBFX, UBFX, BFI and BFC (DDI 0403E.e A5.3.3 table A5-12).
    fn bit_field_or_saturate(&mut self, op1: u32, op2: u32, f: &Fields) -> Exec {
        let (n, d) = (f.n, f.d);
        if !matches!(f.op, 0b10000 | 0b10010 | 0b10100 | 0b10110 | 0b11000 | 0b11010 | 0b11100) {
            return Err(self.undefined());
        }
        // Bit 10 of the first halfword and bit 5 of the second are (0).
        if op1 & (1 << 10) != 0 || op2 & (1 << 5) != 0 {
            return Err(
                self.unpredictable("a bit-field or saturate instruction with a (0) bit set")
            );
        }
        // BFC is BFI with Rn 1111.
        let bfc = f.op == 0b10110 && n == PC;
        if sp_or_pc(d) || (!bfc && n == SP) || (f.op != 0b10110 && n == PC) {
            return Err(self.unpredictable("a bit-field or saturating instruction with SP or PC"));
        }
        let imm5 = (op2 >> 12 & 7) << 2 | op2 >> 6 & 3;
        let low5 = op2 & 0x1F;
        let x = if bfc { 0 } else { self.r[n] };
        let result = match f.op {
            // SSAT and USAT, with sh in bit 1 of op: LSL, or ASR. ASR #0 is
            // SSAT16 or USAT16, of the DSP extension (A7.7.153 and A7.7.214).
            0b10000 | 0b10010 | 0b11000 | 0b11010 => {
                let asr = f.op & 0b10 != 0;
                if asr && imm5 == 0 {
                    return self.saturate16(f.op >= 0b11000, d, n, op2);
                }
                let operand =
                    if asr { i64::from((x as i32) >> imm5) } else { i64::from((x << imm5) as i32) };
                let (lowest, highest) = if f.op < 0b11000 {
                    // SignedSatQ to sat_imm+1 bits (A7.7.152).
                    (-(1i64 << low5), (1i64 << low5) - 1)
                } else {
                    // UnsignedSatQ to sat_imm bits (A7.7.213).
                    (0, (1i64 << low5) - 1)
                };
                let saturated = operand.clamp(lowest, highest);
                if saturated != operand {
                    self.apsr |= Q;
                }
                saturated as u32
            }
            // SBFX and UBFX: width low5+1 from bit imm5.
            0b10100 | 0b11100 => {
                let msbit = imm5 + low5;
                if msbit > 31 {
                    return Err(self.unpredictable("SBFX or UBFX past bit 31"));
                }
                let field = x << (31 - msbit);
                if f.op == 0b10100 {
                    ((field as i32) >> (31 - low5)) as u32
                } else {
                    field >> (31 - low5)
                }
            }
            // BFI and BFC: bits low5 to imm5.
            _ => {
                if low5 < imm5 {
                    return Err(self.unpredictable("BFI or BFC with msb below lsb"));
                }
                let mask = (u32::MAX >> (31 - low5 + imm5)) << imm5;
                self.r[d] & !mask | (x << imm5) & mask
            }
        };
        self.set_reg(d, result);
        Ok(1)
    }

    /// B.W, conditional with encoding T3 and not with T4 (DDI 0403E.e
    /// A7.7.12). Taken, it takes 1+P cycles, and not taken one (100166
    /// 0001-04 table 3-1).
    pub(super) fn wide_branch(&mut self, op1: u32, op2: u32) -> Exec {
        let s = op1 >> 10 & 1;
        let (j1, j2) = (op2 >> 13 & 1, op2 >> 11 & 1);
        let (offset, cond) = if op2 & (1 << 12) != 0 {
            let (i1, i2) = (!(j1 ^ s) & 1, !(j2 ^ s) & 1);
            let imm = s << 24 | i1 << 23 | i2 << 22 | (op1 & 0x3FF) << 12 | (op2 & 0x7FF) << 1;
            (sign_extend(imm, 25), 0xE)
        } else {
            let imm = s << 20 | j2 << 19 | j1 << 18 | (op1 & 0x3F) << 12 | (op2 & 0x7FF) << 1;
            (sign_extend(imm, 21), op1 >> 6 & 0xF)
        };
        if !condition(self.apsr, cond) {
            return Ok(1);
        }
        self.branch_to(self.pc.wrapping_add(offset));
        Ok(1 + REFILL)
    }

    /// Data processing with a shifted register (DDI 0403E.e A5.3.11 tables
    /// A5-22 and A5-23).
    pub(super) fn shifted_register(&mut self, op1: u32, op2: u32) -> Exec {
        let op = op1 >> 5 & 0xF;
        let setflags = op1 & (1 << 4) != 0;
        let (n, d, m) = ((op1 & 0xF) as usize, (op2 >> 8 & 0xF) as usize, (op2 & 0xF) as usize);
        let (kind, imm5) = (op2 >> 4 & 3, (op2 >> 12 & 7) << 2 | op2 >> 6 & 3);
        if op2 & (1 << 15) != 0 {
            return Err(self.unpredictable("a shifted-register instruction with a (0) bit set"));
        }
        let test = d == PC && setflags;
        let bad = match op {
            // AND and EOR, TST and TEQ.
            0b0000 | 0b0100 if test => sp_or_pc(n) || sp_or_pc(m),
            0b0000 | 0b0100 => d == SP || d == PC || sp_or_pc(n) || sp_or_pc(m),
            // BIC, ADC, SBC and RSB.
            0b0001 | 0b1010 | 0b1011 | 0b1110 => sp_or_pc(d) || sp_or_pc(n) || sp_or_pc(m),
            // MOV, which may move to or from SP unless it sets flags.
            0b0010 if n == PC && kind == 0 && imm5 == 0 && !setflags => {
                d == PC || m == PC || (d == SP && m == SP)
            }
            // The shifts by an immediate, RRX, MOVS and MVN.
            0b0010 | 0b0011 if n == PC => sp_or_pc(d) || sp_or_pc(m),
            // ORR and ORN.
            0b0010 | 0b0011 => sp_or_pc(d) || n == SP || sp_or_pc(m),
            // CMN and CMP.
            0b1000 | 0b1101 if test => n == PC || sp_or_pc(m),
            // ADD and SUB to or from SP: to SP only with LSL by up to 3.
            0b1000 | 0b1101 if n == SP => {
                (d == SP && (kind != 0 || imm5 > 3)) || d == PC || sp_or_pc(m)
            }
            0b1000 | 0b1101 => d == SP || d == PC || n == PC || sp_or_pc(m),
            0b0110 => return self.pack(op1, op2),
            _ => return Err(self.undefined()),
        };
        if bad {
            return Err(self.unpredictable("SP or PC where 32-bit data processing forbids it"));
        }
        let (shifted, carry) = shift_by_immediate_c(self.reg(m), kind, imm5, self.flag(flag::C));
        let x = self.reg(n);
        let logical = |cpu: &mut Cpu, result: u32| {
            if !test {
                cpu.set_reg(d, result);
            }
            if setflags {
                cpu.set_nz(result);
                cpu.set_flag(flag::C, carry);
            }
        };
        let c = self.flag(flag::C);
        match op {
            0b0000 => logical(self, x & shifted),
            0b0001 => logical(self, x & !shifted),
            0b0010 if n == PC => logical(self, shifted),
            0b0010 => logical(self, x | shifted),
            0b0011 if n == PC => logical(self, !shifted),
            0b0011 => logical(self, x | !shifted),
            0b0100 => logical(self, x ^ shifted),
            op => {
                let (result, c, v) = match op {
                    0b1000 => add_with_carry(x, shifted, false),
                    0b1010 => add_with_carry(x, shifted, c),
                    0b1011 => add_with_carry(x, !shifted, c),
                    0b1101 => add_with_carry(x, !shifted, true),
                    _ => add_with_carry(!x, shifted, true),
                };
                if !test {
                    self.set_reg(d, result);
                }
                if setflags {
                    self.set_nzcv(result, c, v);
                }
            }
        }
        Ok(1)
    }

    /// Data processing with registers: shifts by a register, extends,
    /// parallel addition and subtraction, and the miscellaneous operations
    /// (DDI 0403E.e A5.3.12 table A5-24, A5.3.13 to A5.3.15).
    pub(super) fn register(&mut self, op1: u32, op2: u32) -> Exec {
        if op2 >> 12 != 0xF {
            return Err(self.undefined());
        }
        let (a, b) = (op1 >> 4 & 0xF, op2 >> 4 & 0xF);
        let (n, d, m) = ((op1 & 0xF) as usize, (op2 >> 8 & 0xF) as usize, (op2 & 0xF) as usize);
        match (a, b) {
            // LSL, LSR, ASR and ROR by a register, with S in bit 0.
            (0..=7, 0) => {
                if sp_or_pc(d) || sp_or_pc(n) || sp_or_pc(m) {
                    return Err(self.unpredictable("a shift by a register with SP or PC"));
                }
                let amount = self.r[m] & 0xFF;
                let (result, carry) =
                    shift_by_register_c(self.r[n], a >> 1, amount, self.flag(flag::C));
                self.set_reg(d, result);
                if a & 1 != 0 {
                    self.set_nz(result);
                    self.set_flag(flag::C, carry);
                }
            }
            // SXTH, UXTH, SXTB and UXTB, rotated by 0, 8, 16 or 24.
            (0b0000 | 0b0001 | 0b0100 | 0b0101, 8..=15) if n == PC => {
                if op2 & (1 << 6) != 0 || sp_or_pc(d) || sp_or_pc(m) {
                    return Err(self.unpredictable("an extend with SP, PC or a (0) bit set"));
                }
                let value = self.r[m].rotate_right(8 * (b & 3));
                self.set_reg(
                    d,
                    match a {
                        0b0000 => sign_extend(value & 0xFFFF, 16),
                        0b0001 => value & 0xFFFF,
                        0b0100 => sign_extend(value & 0xFF, 8),
                        _ => value & 0xFF,
                    },
                );
            }
            // The extends that add, and those of two bytes.
            (0..=5, 8..=15) => {
                if op2 & (1 << 6) != 0 {
                    return Err(self.unpredictable("an extend with a (0) bit set"));
                }
                return self.extend_and_add(a, d, n, m, b & 3);
            }
            (8..=15, 0..=7) => return self.parallel(a & 7, b, d, n, m),
            // QADD, QDADD, QSUB and QDSUB, SEL, and REV, REV16, RBIT, REVSH
            // and CLZ.
            (8..=11, 8..=11) => {
                let op = (a & 3, b & 3);
                match op {
                    (0, op) => return self.saturating(op, d, n, m),
                    (2, 0) => return self.select(d, n, m),
                    _ => {}
                }
                if matches!(op, (2 | 3, 1..=3)) {
                    return Err(self.undefined());
                }
                // Rm is in both halfwords, and they must agree (Consistent()).
                if n != m || sp_or_pc(d) || sp_or_pc(m) {
                    return Err(self.unpredictable("a miscellaneous operation with SP or PC"));
                }
                let x = self.r[m];
                self.set_reg(
                    d,
                    match op {
                        (1, 0) => x.swap_bytes(),
                        (1, 1) => (x & 0xFF00_FF00) >> 8 | (x & 0x00FF_00FF) << 8,
                        (1, 2) => x.reverse_bits(),
                        (1, _) => sign_extend((x & 0xFF) << 8 | x >> 8 & 0xFF, 16),
                        _ => x.leading_zeros(),
                    },
                );
            }
            _ => return Err(self.undefined()),
        }
        Ok(1)
    }

    /// MUL, MLA and MLS, and those of the DSP extension (DDI 0403E.e
    /// A5.3.16 table A5-28).
    pub(super) fn multiply(&mut self, op1: u32, op2: u32) -> Exec {
        if op2 >> 6 & 3 != 0 {
            return Err(self.undefined());
        }
        let (n, a, d, m) = (
            (op1 & 0xF) as usize,
            (op2 >> 12 & 0xF) as usize,
            (op2 >> 8 & 0xF) as usize,
            (op2 & 0xF) as usize,
        );
        match (op1 >> 4 & 7, op2 >> 4 & 3) {
            (0, op @ (0 | 1)) => {
                let mls = op == 1;
                // MLA with Ra 1111 is MUL.
                let mul = !mls && a == PC;
                if sp_or_pc(d) || sp_or_pc(n) || sp_or_pc(m) || a == SP || (mls && a == PC) {
                    return Err(self.unpredictable("a multiply with SP or PC"));
                }
                let product = self.r[n].wrapping_mul(self.r[m]);
                self.set_reg(
                    d,
                    match (mul, mls) {
                        (true, _) => product,
                        (_, true) => self.r[a].wrapping_sub(product),
                        _ => self.r[a].wrapping_add(product),
                    },
                );
                Ok(1)
            }
            (0b111, 0) => self.sum_of_differences(d, n, m, a),
            (0 | 0b111, _) => Err(self.undefined()),
            (op, op2) => self.dsp_multiply(op, op2, d, n, m, a),
        }
    }

    /// SMULL, UMULL, SMLAL, UMLAL, SDIV and UDIV, and the long multiplies
    /// of the DSP extension (DDI 0403E.e A5.3.17 table A5-29).
    pub(super) fn long_multiply_or_divide(&mut self, op1: u32, op2: u32) -> Exec {
        let (n, lo, hi, m) = (
            (op1 & 0xF) as usize,
            (op2 >> 12 & 0xF) as usize,
            (op2 >> 8 & 0xF) as usize,
            (op2 & 0xF) as usize,
        );
        match (op1 >> 4 & 7, op2 >> 4 & 0xF) {
            // SDIV and UDIV, with Rd where RdHi is, and (1) bits where RdLo
            // is. Division by zero gives 0, or with CCR.DIV_0_TRP set raises
            // a DIVBYZERO UsageFault (A7.7.127, A7.7.195 and B3.2.8).
            (op @ (1 | 3), 0xF) => {
                if lo != 0xF {
                    return Err(self.unpredictable("SDIV or UDIV with a (1) bit clear"));
                }
                if sp_or_pc(hi) || sp_or_pc(n) || sp_or_pc(m) {
                    return Err(self.unpredictable("a divide with SP or PC"));
                }
                let (x, y) = (self.r[n], self.r[m]);
                if y == 0 && self.scs.div_0_trp {
                    return Err(Trap::Raise(
                        Fault::DivideByZero,
                        "a divide by zero with CCR.DIV_0_TRP set",
                    ));
                }
                self.set_reg(
                    hi,
                    match (y, op) {
                        (0, _) => 0,
                        (_, 1) => (x as i32).wrapping_div(y as i32) as u32,
                        _ => x / y,
                    },
                );
                Ok(divide_cycles(op == 1, x, y))
            }
            // SMULL, UMULL, SMLAL and UMLAL.
            (op @ (0 | 2 | 4 | 6), 0) => {
                if sp_or_pc(lo) || sp_or_pc(hi) || sp_or_pc(n) || sp_or_pc(m) || lo == hi {
                    return Err(self.unpredictable("a long multiply with SP, PC, or RdLo as RdHi"));
                }
                let (x, y) = (self.r[n], self.r[m]);
                let product = if op & 2 == 0 {
                    (i64::from(x as i32) * i64::from(y as i32)) as u64
                } else {
                    u64::from(x) * u64::from(y)
                };
                let accumulator = u64::from(self.r[hi]) << 32 | u64::from(self.r[lo]);
                let result = if op & 4 != 0 { product.wrapping_add(accumulator) } else { product };
                self.set_reg(lo, result as u32);
                self.set_reg(hi, (result >> 32) as u32);
                Ok(1)
            }
            (op @ 4, op2 @ 0b1000..=0b1101)
            | (op @ 5, op2 @ (0b1100 | 0b1101))
            | (op @ 6, op2 @ 0b0110) => self.dsp_long_multiply(op, op2, lo, hi, n, m),
            _ => Err(self.undefined()),
        }
    }
}
