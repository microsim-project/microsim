//! The instructions that work on the register file and the status register
//! alone, which every AVR core has alike.
//!
//! They take the same cycles on AVRe, AVRe+ and AVRxt: the instruction
//! descriptions in DS40002198B chapter 6 give one column's numbers in the
//! others. Each core decodes what it has beside them.

/// CPU clock cycles taken by one instruction.
pub type Cycles = u8;

/// Bit masks of the status register.
pub mod flag {
    pub const C: u8 = 1 << 0;
    pub const Z: u8 = 1 << 1;
    pub const N: u8 = 1 << 2;
    pub const V: u8 = 1 << 3;
    pub const S: u8 = 1 << 4;
    pub const H: u8 = 1 << 5;
    pub const T: u8 = 1 << 6;
    pub const I: u8 = 1 << 7;
}

/// The low bytes of the pointer registers.
pub(crate) const X: usize = 26;
pub(crate) const Y: usize = 28;
pub(crate) const Z: usize = 30;

// Which flags each class of instruction updates.
const FLAGS_ARITH: u8 = flag::H | flag::S | flag::V | flag::N | flag::Z | flag::C;
const FLAGS_SHIFT: u8 = flag::S | flag::V | flag::N | flag::Z | flag::C;
const FLAGS_LOGIC: u8 = flag::S | flag::V | flag::N | flag::Z;
const FLAGS_MUL: u8 = flag::Z | flag::C;

/// The register file and the status register, for one instruction.
pub(crate) struct Alu<'a> {
    pub r: &'a mut [u8; 32],
    pub sreg: &'a mut u8,
}

/// The register of the operand Rd, of five bits.
#[inline(always)]
pub(crate) fn operand_d(op: u16) -> usize {
    usize::from((op >> 4) & 0x1F)
}

/// The register of the operand Rr, of five bits.
#[inline(always)]
pub(crate) fn operand_r(op: u16) -> usize {
    usize::from((op & 0x0F) | ((op >> 5) & 0x10))
}

/// The bit that the operand b names.
#[inline(always)]
pub(crate) fn operand_bit(op: u16) -> u8 {
    1 << (op & 7)
}

/// The displacement q of LDD and STD.
#[inline(always)]
pub(crate) fn operand_q(op: u16) -> u16 {
    (op & 0x07) | ((op >> 7) & 0x18) | ((op >> 8) & 0x20)
}

impl Alu<'_> {
    /// The instructions whose top nibble is 0 but NOP and the multiplications:
    /// MOVW, CPC, SBC and ADD. `None` for those.
    #[inline(always)]
    pub fn nibble_0(&mut self, op: u16) -> Option<Cycles> {
        let (d, r) = (operand_d(op), operand_r(op));
        match (op >> 8) & 0xF {
            0x1 => {
                // MOVW
                let d = usize::from((op >> 4) & 0xF) * 2;
                let r = usize::from(op & 0xF) * 2;
                self.r[d] = self.r[r];
                self.r[d + 1] = self.r[r + 1];
            }
            0x4..=0x7 => {
                // CPC
                self.sub8(self.r[d], self.r[r], true);
            }
            0x8..=0xB => self.r[d] = self.sub8(self.r[d], self.r[r], true), // SBC
            0xC..=0xF => self.r[d] = self.add8(self.r[d], self.r[r], false), // ADD
            _ => return None,
        }
        Some(1)
    }

    /// MULS, MULSU, FMUL, FMULS and FMULSU, whose top byte is 0x02 or 0x03.
    #[inline(always)]
    pub fn multiply_signed(&mut self, op: u16) -> Cycles {
        if op & 0x0100 == 0 {
            // MULS
            let a = i32::from(self.r[usize::from(16 + ((op >> 4) & 0x0F))] as i8);
            let b = i32::from(self.r[usize::from(16 + (op & 0xF))] as i8);
            self.mul_result((a * b) as u16, false);
            return 2;
        }
        let a = self.r[usize::from(16 + ((op >> 4) & 7))];
        let b = self.r[usize::from(16 + (op & 7))];
        let fractional = op & 0x88 != 0;
        let (a_signed, b_signed) = match (op & 0x80 != 0, op & 0x08 != 0) {
            #[expect(clippy::match_same_arms, reason = "one arm per instruction, as named")]
            (false, false) => (true, false), // MULSU
            (false, true) => (false, false), // FMUL
            (true, false) => (true, true),   // FMULS
            (true, true) => (true, false),   // FMULSU
        };
        let a = if a_signed { i32::from(a as i8) } else { i32::from(a) };
        let b = if b_signed { i32::from(b as i8) } else { i32::from(b) };
        self.mul_result((a * b) as u16, fractional);
        2
    }

    /// MUL.
    #[inline(always)]
    pub fn multiply(&mut self, op: u16) -> Cycles {
        let product = u16::from(self.r[operand_d(op)]) * u16::from(self.r[operand_r(op)]);
        self.mul_result(product, false);
        2
    }

    /// CP, SUB and ADC, whose top nibble is 1. CPSE has it too, and is the
    /// core's.
    #[inline(always)]
    pub fn nibble_1(&mut self, op: u16) -> Cycles {
        let (d, r) = (operand_d(op), operand_r(op));
        match (op >> 10) & 3 {
            1 => {
                // CP
                self.sub8(self.r[d], self.r[r], false);
            }
            2 => self.r[d] = self.sub8(self.r[d], self.r[r], false), // SUB
            _ => self.r[d] = self.add8(self.r[d], self.r[r], true),  // ADC
        }
        1
    }

    /// AND, EOR, OR and MOV, whose top nibble is 2.
    #[inline(always)]
    pub fn nibble_2(&mut self, op: u16) -> Cycles {
        let (d, r) = (operand_d(op), operand_r(op));
        match (op >> 10) & 3 {
            0 => self.r[d] = self.logic(self.r[d] & self.r[r]), // AND
            1 => self.r[d] = self.logic(self.r[d] ^ self.r[r]), // EOR
            2 => self.r[d] = self.logic(self.r[d] | self.r[r]), // OR
            _ => self.r[d] = self.r[r],                         // MOV
        }
        1
    }

    /// CPI, SBCI, SUBI, ORI, ANDI and LDI, whose top nibbles are 3 to 7 and
    /// 0xE.
    #[inline(always)]
    pub fn immediate(&mut self, op: u16) -> Cycles {
        let d = usize::from(16 + ((op >> 4) & 0x0F));
        let k = (((op >> 4) & 0xF0) | (op & 0x0F)) as u8;
        match op >> 12 {
            0x3 => {
                // CPI
                self.sub8(self.r[d], k, false);
            }
            0x4 => self.r[d] = self.sub8(self.r[d], k, true), // SBCI
            0x5 => self.r[d] = self.sub8(self.r[d], k, false), // SUBI
            0x6 => self.r[d] = self.logic(self.r[d] | k),     // ORI
            0x7 => self.r[d] = self.logic(self.r[d] & k),     // ANDI
            _ => self.r[d] = k,                               // LDI
        }
        1
    }

    /// BLD.
    #[inline(always)]
    pub fn bit_load(&mut self, op: u16) -> Cycles {
        let (d, bit) = (operand_d(op), operand_bit(op));
        if *self.sreg & flag::T != 0 {
            self.r[d] |= bit;
        } else {
            self.r[d] &= !bit;
        }
        1
    }

    /// BST.
    #[inline(always)]
    pub fn bit_store(&mut self, op: u16) -> Cycles {
        self.flag_set(flag::T, self.r[operand_d(op)] & operand_bit(op) != 0);
        1
    }

    /// The instructions on one register, whose top seven bits are 0x94: COM,
    /// NEG, SWAP, INC, ASR, LSR, ROR and DEC, and BSET and BCLR. `None` for
    /// the others that start so.
    #[inline(always)]
    pub fn one_operand(&mut self, op: u16) -> Option<Cycles> {
        let d = operand_d(op);
        let a = self.r[d];
        match op & 0xF {
            0x0 => {
                // COM
                let res = !a;
                self.r[d] = res;
                self.update(FLAGS_SHIFT, true, res, false, false);
            }
            0x1 => {
                // NEG
                let res = 0u8.wrapping_sub(a);
                self.r[d] = res;
                self.update(FLAGS_ARITH, res != 0, res, res == 0x80, (res | a) & 0x08 != 0);
            }
            0x2 => self.r[d] = a.rotate_left(4), // SWAP
            0x3 => {
                // INC
                let res = a.wrapping_add(1);
                self.r[d] = res;
                self.update(FLAGS_LOGIC, false, res, res == 0x80, false);
            }
            0x5 => self.r[d] = self.shift_result(a, (a >> 1) | (a & 0x80)), // ASR
            0x6 => self.r[d] = self.shift_result(a, a >> 1),                // LSR
            0x7 => {
                // ROR
                let carry_in = if *self.sreg & flag::C != 0 { 0x80 } else { 0 };
                self.r[d] = self.shift_result(a, (a >> 1) | carry_in);
            }
            0x8 if op & 0x0100 == 0 => {
                // BSET and BCLR
                let bit = 1u8 << ((op >> 4) & 7);
                self.flag_set(bit, op & 0x80 == 0);
            }
            0xA => {
                // DEC
                let res = a.wrapping_sub(1);
                self.r[d] = res;
                self.update(FLAGS_LOGIC, false, res, res == 0x7F, false);
            }
            _ => return None,
        }
        Some(1)
    }

    /// ADIW and SBIW.
    #[inline(always)]
    pub fn word_immediate(&mut self, op: u16) -> Cycles {
        let d = usize::from(24 + ((op >> 4) & 3) * 2);
        let k = ((op >> 2) & 0x30) | (op & 0x0F);
        let a = u16::from_le_bytes([self.r[d], self.r[d + 1]]);
        let (res, carry, overflow);
        if op & 0x0100 == 0 {
            res = a.wrapping_add(k);
            overflow = !a & res & 0x8000 != 0;
            carry = !res & a & 0x8000 != 0;
        } else {
            res = a.wrapping_sub(k);
            overflow = a & !res & 0x8000 != 0;
            carry = res & !a & 0x8000 != 0;
        }
        [self.r[d], self.r[d + 1]] = res.to_le_bytes();
        self.bits_update(FLAGS_SHIFT, carry, res == 0, res & 0x8000 != 0, overflow, false);
        2
    }

    #[inline(always)]
    fn flag_set(&mut self, mask: u8, value: bool) {
        if value {
            *self.sreg |= mask;
        } else {
            *self.sreg &= !mask;
        }
    }

    /// Update the flags in `mask`. N and Z come from the 8-bit result.
    #[inline(always)]
    fn update(&mut self, mask: u8, c: bool, res: u8, v: bool, h: bool) {
        self.bits_update(mask, c, res == 0, res & 0x80 != 0, v, h);
    }

    #[inline(always)]
    fn bits_update(&mut self, mask: u8, c: bool, z: bool, n: bool, v: bool, h: bool) {
        let bits = u8::from(c)
            | u8::from(z) << 1
            | u8::from(n) << 2
            | u8::from(v) << 3
            | u8::from(n ^ v) << 4
            | u8::from(h) << 5;
        *self.sreg = (*self.sreg & !mask) | (bits & mask);
    }

    /// ADD and ADC.
    #[inline(always)]
    fn add8(&mut self, a: u8, b: u8, with_carry: bool) -> u8 {
        let carry_in = u8::from(with_carry && *self.sreg & flag::C != 0);
        let res = a.wrapping_add(b).wrapping_add(carry_in);
        let carries = (a & b) | (b & !res) | (!res & a);
        let overflow = (a & b & !res) | (!a & !b & res);
        self.update(
            FLAGS_ARITH,
            carries & 0x80 != 0,
            res,
            overflow & 0x80 != 0,
            carries & 0x08 != 0,
        );
        res
    }

    /// SUB, SUBI, CP and CPI, and with `with_carry` SBC, SBCI and CPC.
    ///
    /// The carry variants also chain the zero flag: Z stays set only if it was
    /// set before, so that a multi-byte compare tests the whole value.
    #[inline(always)]
    fn sub8(&mut self, a: u8, b: u8, with_carry: bool) -> u8 {
        let carry_in = u8::from(with_carry && *self.sreg & flag::C != 0);
        let res = a.wrapping_sub(b).wrapping_sub(carry_in);
        let borrows = (!a & b) | (b & res) | (res & !a);
        let overflow = (a & !b & !res) | (!a & b & res);
        let zero = res == 0 && (!with_carry || *self.sreg & flag::Z != 0);
        self.bits_update(
            FLAGS_ARITH,
            borrows & 0x80 != 0,
            zero,
            res & 0x80 != 0,
            overflow & 0x80 != 0,
            borrows & 0x08 != 0,
        );
        res
    }

    /// AND, OR, EOR and their immediate forms.
    #[inline(always)]
    fn logic(&mut self, res: u8) -> u8 {
        self.update(FLAGS_LOGIC, false, res, false, false);
        res
    }

    /// ASR, LSR and ROR: carry is the bit shifted out, and V = N xor C.
    #[inline(always)]
    fn shift_result(&mut self, a: u8, res: u8) -> u8 {
        let carry = a & 1 != 0;
        let negative = res & 0x80 != 0;
        self.update(FLAGS_SHIFT, carry, res, negative ^ carry, false);
        res
    }

    fn mul_result(&mut self, product: u16, fractional: bool) {
        let res = if fractional { product << 1 } else { product };
        self.r[0] = res as u8;
        self.r[1] = (res >> 8) as u8;
        self.bits_update(FLAGS_MUL, product & 0x8000 != 0, res == 0, false, false, false);
    }
}

/// LDS, STS, JMP and CALL take a second word.
pub(crate) fn is_two_word(op: u16) -> bool {
    op & 0xFC0F == 0x9000 || op & 0xFE0C == 0x940C
}

/// What a load whose low opcode nibble is `kind` does into r`d`, if the
/// result is undefined: one through a pointer that it also increments or
/// decrements, into a byte of that pointer.
///
/// DS40002198B sections 6.66, 6.67 and 6.68 (LD through X, Y and Z) and
/// 6.72.1 (LPM): "The result of these combinations is undefined". Section
/// 6.53.1 says the same of ELPM, which the classic core checks where it has
/// ELPM.
pub(crate) fn undefined_load(kind: u16, d: usize) -> Option<&'static str> {
    let (pointer, what) = match kind {
        0x1 | 0x2 => (Z, "LD r30 or r31 through Z+ or -Z"),
        0x5 => (Z, "LPM r30, Z+ or LPM r31, Z+"),
        0x9 | 0xA => (Y, "LD r28 or r29 through Y+ or -Y"),
        0xD | 0xE => (X, "LD r26 or r27 through X+ or -X"),
        _ => return None,
    };
    (d == pointer || d == pointer + 1).then_some(what)
}

/// What a store whose low opcode nibble is `kind` does from r`d`, if the
/// result is undefined: [`undefined_load`] for stores.
///
/// DS40002198B sections 6.114, 6.115 and 6.116 (ST through X, Y and Z):
/// "The result of these combinations is undefined".
pub(crate) fn undefined_store(kind: u16, d: usize) -> Option<&'static str> {
    let (pointer, what) = match kind {
        0x1 | 0x2 => (Z, "ST r30 or r31 through Z+ or -Z"),
        0x9 | 0xA => (Y, "ST r28 or r29 through Y+ or -Y"),
        0xD | 0xE => (X, "ST r26 or r27 through X+ or -X"),
        _ => return None,
    };
    (d == pointer || d == pointer + 1).then_some(what)
}

pub(crate) fn sign_extend(value: u16, bits: u32) -> i32 {
    let sign = 1i32 << (bits - 1);
    (i32::from(value) ^ sign) - sign
}
