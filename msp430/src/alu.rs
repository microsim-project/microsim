//! The arithmetic and logic of the instructions, and the status bits they
//! set, as pure functions of their operands.
//!
//! The MSP430 CPU and CPUX share them. SLAU144K section 3.4.6 describes
//! each instruction's status bits for bytes and words, and SLAU445I section
//! 4.6.3 for CPUX's 20-bit address-words as well.

use crate::decode::Width;

/// How wide an operand is: a byte, a word, or CPUX's 20-bit address-word.
///
/// SLAU445I section 4.5.2.1, table 4-11.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Size {
    Byte,
    Word,
    Address,
}

impl Size {
    /// The bits a value of this size has.
    pub(crate) fn mask(self) -> u32 {
        match self {
            Size::Byte => 0xFF,
            Size::Word => 0xFFFF,
            Size::Address => 0xF_FFFF,
        }
    }

    /// The most significant bit of a value of this size, its sign.
    pub(crate) fn sign(self) -> u32 {
        match self {
            Size::Byte => 0x80,
            Size::Word => 0x8000,
            Size::Address => 0x8_0000,
        }
    }
}

impl From<Width> for Size {
    fn from(width: Width) -> Size {
        match width {
            Width::Byte => Size::Byte,
            Width::Word => Size::Word,
        }
    }
}

/// The status bits an operation sets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Flags {
    pub n: bool,
    pub z: bool,
    pub c: bool,
    /// V, or `None` where the operation leaves it undefined.
    pub v: Option<bool>,
}

/// N and Z of `result`, a value of `size`.
fn nz(result: u32, size: Size) -> (bool, bool) {
    (result & size.sign() != 0, result & size.mask() == 0)
}

/// `a + b + carry`, as ADD, ADDC, SUB, SUBC and CMP compute it: SUB adds
/// the source's ones' complement and 1. C is the carry out of the MSB, and
/// V is set when two operands of one sign give a result of the other.
/// SLAU144K table 3-1 and sections 3.4.6.2, 3.4.6.3, 3.4.6.46 and 3.4.6.47,
/// and SLAU445I table 4-1 for the address-word.
pub(crate) fn add(a: u32, b: u32, carry: bool, size: Size) -> (u32, Flags) {
    let mask = size.mask();
    let sum = (a & mask) + (b & mask) + u32::from(carry);
    let result = sum & mask;
    let v = (a ^ result) & (b ^ result) & size.sign() != 0;
    let (n, z) = nz(result, size);
    (result, Flags { n, z, c: sum > mask, v: Some(v) })
}

/// The status bits of AND and BIT: C is the inverse of Z, and V is reset.
/// SLAU144K sections 3.4.6.4 and 3.4.6.7.
pub(crate) fn and(src: u32, dst: u32, size: Size) -> (u32, Flags) {
    let result = src & dst & size.mask();
    let (n, z) = nz(result, size);
    (result, Flags { n, z, c: !z, v: Some(false) })
}

/// XOR: C is the inverse of Z, and V is "Set if both operands are
/// negative". SLAU144K section 3.4.6.51.
pub(crate) fn xor(src: u32, dst: u32, size: Size) -> (u32, Flags) {
    let result = (src ^ dst) & size.mask();
    let (n, z) = nz(result, size);
    let v = src & dst & size.sign() != 0;
    (result, Flags { n, z, c: !z, v: Some(v) })
}

/// DADD: the operands as BCD digits, two in a byte, four in a word and
/// five in an address-word, and the carry, added decimally. C is set if
/// the result is "greater than 9999" for a word or "greater than 99" for a
/// byte, and V is undefined. `None` when a digit is above 9: "The result is
/// not defined for non-BCD numbers". SLAU144K section 3.4.6.16, and
/// SLAU445I section 4.6.3.11 for DADDX.A.
pub(crate) fn dadd(src: u32, dst: u32, carry: bool, size: Size) -> Option<(u32, Flags)> {
    let digits = match size {
        Size::Byte => 2,
        Size::Word => 4,
        Size::Address => 5,
    };
    let mut carry = u32::from(carry);
    let mut result = 0;
    for digit in 0..digits {
        let shift = 4 * digit;
        let (a, b) = ((src >> shift) & 0xF, (dst >> shift) & 0xF);
        if a > 9 || b > 9 {
            return None;
        }
        let mut sum = a + b + carry;
        carry = u32::from(sum > 9);
        if sum > 9 {
            sum -= 10;
        }
        result |= sum << shift;
    }
    let (n, z) = nz(result, size);
    Some((result, Flags { n, z, c: carry != 0, v: None }))
}

/// RRA: shift right, the MSB staying, the LSB into C, and V reset.
/// SLAU144K section 3.4.6.40.
pub(crate) fn rra(value: u32, size: Size) -> (u32, Flags) {
    let value = value & size.mask();
    let result = (value >> 1) | (value & size.sign());
    let (n, z) = nz(result, size);
    (result, Flags { n, z, c: value & 1 != 0, v: Some(false) })
}

/// RRC: shift right, C into the MSB and the LSB into C.
///
/// V is reset. Table 3-12 of SLAU144K marks V as affected, but the
/// description of RRC says "V: Reset", section 3.4.6.41, as does that of
/// SLAU445I, section 4.6.2.41.
pub(crate) fn rrc(value: u32, carry: bool, size: Size) -> (u32, Flags) {
    let value = value & size.mask();
    let result = (value >> 1) | if carry { size.sign() } else { 0 };
    let (n, z) = nz(result, size);
    (result, Flags { n, z, c: value & 1 != 0, v: Some(false) })
}

/// RLAM's shift by one: left, 0 into the LSB and the MSB into C. V is
/// undefined. SLAU445I section 4.6.3.22.
pub(crate) fn rla(value: u32, size: Size) -> (u32, Flags) {
    let value = value & size.mask();
    let result = (value << 1) & size.mask();
    let (n, z) = nz(result, size);
    (result, Flags { n, z, c: value & size.sign() != 0, v: None })
}

/// SXT: bit 7 into the bits above it, as many as `size` has. C is the
/// inverse of Z, and V is reset. SLAU144K section 3.4.6.49, and SLAU445I
/// section 4.6.2.49 for CPUX's registers, whose bits 19 to 8 it sets.
pub(crate) fn sxt(value: u32, size: Size) -> (u32, Flags) {
    let result = (i32::from(value as u8 as i8) as u32) & size.mask();
    let (n, z) = nz(result, size);
    (result, Flags { n, z, c: !z, v: Some(false) })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// SLAU144K section 3.4.6.16: 0099h + 0001h is 0100h in BCD.
    #[test]
    fn dadd_carries_from_digit_to_digit() {
        let (result, flags) = dadd(0x0001, 0x0099, false, Size::Word).unwrap();
        assert_eq!(result, 0x0100);
        assert!(!flags.c);
        assert_eq!(flags.v, None);
    }

    /// C is set when the result does not fit: above 99 for a byte.
    #[test]
    fn dadd_sets_carry_above_99_for_a_byte() {
        let (result, flags) = dadd(0x01, 0x99, false, Size::Byte).unwrap();
        assert_eq!((result, flags.c, flags.z), (0x00, true, true));
    }

    /// The carry in counts as a decimal 1.
    #[test]
    fn dadd_adds_the_carry() {
        assert_eq!(dadd(0x0000, 0x0009, true, Size::Word).unwrap().0, 0x0010);
    }

    /// A digit above 9 has no defined result.
    #[test]
    fn dadd_of_a_digit_above_9_is_undefined() {
        assert_eq!(dadd(0x000A, 0x0000, false, Size::Word), None);
    }

    /// SLAU445I section 4.6.3.11: DADDX.A adds five digits, and carries
    /// above 99999.
    #[test]
    fn dadd_of_an_address_word_has_five_digits() {
        let (result, flags) = dadd(0x0_0001, 0x9_9999, false, Size::Address).unwrap();
        assert_eq!((result, flags.c, flags.z), (0, true, true));
        assert_eq!(dadd(0x0_0001, 0x0_9999, false, Size::Address).unwrap().0, 0x1_0000);
    }

    /// SLAU445I section 4.6.4.1: ADDA sets C on "a carry from the 20-bit
    /// result", and N from bit 19.
    #[test]
    fn add_of_address_words_carries_out_of_bit_19() {
        let (result, flags) = add(0xF_FFFF, 1, false, Size::Address);
        assert_eq!((result, flags.c, flags.z, flags.n), (0, true, true, false));
        let (result, flags) = add(0x7_FFFF, 1, false, Size::Address);
        assert_eq!((result, flags.n, flags.v), (0x8_0000, true, Some(true)));
    }

    /// SLAU445I section 4.6.3.22: RLAM loads C from the MSB, and leaves V
    /// undefined.
    #[test]
    fn rla_moves_the_msb_into_carry() {
        let (result, flags) = rla(0x8_0001, Size::Address);
        assert_eq!((result, flags.c, flags.v), (0x0_0002, true, None));
        let (result, flags) = rla(0x4000, Size::Word);
        assert_eq!((result, flags.c, flags.n), (0x8000, false, true));
    }

    /// SLAU445I section 4.6.2.49: SXT in a register sets bits 19 to 8.
    #[test]
    fn sxt_of_an_address_word_extends_through_bit_19() {
        assert_eq!(sxt(0x0_0080, Size::Address).0, 0xF_FF80);
        assert_eq!(sxt(0x1_2345, Size::Address).0, 0x0_0045);
    }

    /// SXT of 80h is 0FF80h, negative.
    #[test]
    fn sxt_extends_bit_7() {
        let (result, flags) = sxt(0x1280, Size::Word);
        assert_eq!(result, 0xFF80);
        assert!(flags.n && flags.c && !flags.z);
    }
}
