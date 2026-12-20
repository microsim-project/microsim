//! The 32-bit data-processing instructions with immediates, and the wide
//! branches (DDI 0403E.e A5.3.1 to A5.3.4).
//!
//! Each takes one cycle, and a taken branch 1+P (100166 0001-04 table
//! 3-1).

use super::{Cpu, Exec, PC, REFILL, SP};
use crate::alu::{add_with_carry, condition, flag, sign_extend};

/// The Q flag of APSR, set by saturation (DDI 0403E.e A2.3.2).
const Q: u32 = 1 << 27;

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
fn sp_or_pc(r: usize) -> bool {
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
                self.r[d] = if f.op == 0b00100 { imm16 } else { imm16 << 16 | self.r[d] & 0xFFFF };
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
            // SSAT16 or USAT16, of the DSP extension (A7.7.150).
            0b10000 | 0b10010 | 0b11000 | 0b11010 => {
                let asr = f.op & 0b10 != 0;
                if asr && imm5 == 0 {
                    return Err(self.unsupported("SSAT16 or USAT16, which are not modelled yet"));
                }
                let operand =
                    if asr { i64::from((x as i32) >> imm5) } else { i64::from((x << imm5) as i32) };
                let (lowest, highest) = if f.op < 0b11000 {
                    // SignedSatQ to sat_imm+1 bits (A7.7.140).
                    (-(1i64 << low5), (1i64 << low5) - 1)
                } else {
                    // UnsignedSatQ to sat_imm bits (A7.7.212).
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
        self.r[d] = result;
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
}
