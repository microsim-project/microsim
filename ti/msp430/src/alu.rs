//! The arithmetic and logic of the instructions, and the status bits they
//! set, as pure functions of their operands.
//!
//! SLAU144K section 3.4.6 describes each instruction's status bits.

use crate::decode::Width;

/// The status bits an operation sets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Flags {
    pub n: bool,
    pub z: bool,
    pub c: bool,
    /// V, or `None` where the operation leaves it undefined.
    pub v: Option<bool>,
}

/// N and Z of `result`, a value of `width`.
fn nz(result: u16, width: Width) -> (bool, bool) {
    (result & width.sign() != 0, result & width.mask() == 0)
}

/// `a + b + carry`, as ADD, ADDC, SUB, SUBC and CMP compute it: SUB adds
/// the source's ones' complement and 1. C is the carry out of the MSB, and
/// V is set when two operands of one sign give a result of the other.
/// SLAU144K table 3-1 and sections 3.4.6.2, 3.4.6.3, 3.4.6.46 and 3.4.6.47.
pub(crate) fn add(a: u16, b: u16, carry: bool, width: Width) -> (u16, Flags) {
    let mask = u32::from(width.mask());
    let sum = (u32::from(a) & mask) + (u32::from(b) & mask) + u32::from(carry);
    let result = (sum & mask) as u16;
    let sign = width.sign();
    let v = (a ^ result) & (b ^ result) & sign != 0;
    let (n, z) = nz(result, width);
    (result, Flags { n, z, c: sum > mask, v: Some(v) })
}

/// The status bits of AND and BIT: C is the inverse of Z, and V is reset.
/// SLAU144K sections 3.4.6.4 and 3.4.6.7.
pub(crate) fn and(src: u16, dst: u16, width: Width) -> (u16, Flags) {
    let result = src & dst & width.mask();
    let (n, z) = nz(result, width);
    (result, Flags { n, z, c: !z, v: Some(false) })
}

/// XOR: C is the inverse of Z, and V is "Set if both operands are
/// negative". SLAU144K section 3.4.6.51.
pub(crate) fn xor(src: u16, dst: u16, width: Width) -> (u16, Flags) {
    let result = (src ^ dst) & width.mask();
    let (n, z) = nz(result, width);
    let v = src & dst & width.sign() != 0;
    (result, Flags { n, z, c: !z, v: Some(v) })
}

/// DADD: the operands as BCD digits, four in a word and two in a byte, and
/// the carry, added decimally. C is set if the result is "greater than
/// 9999" for a word or "greater than 99" for a byte, and V is undefined.
/// `None` when a digit is above 9: "The result is not defined for non-BCD
/// numbers". SLAU144K section 3.4.6.16.
pub(crate) fn dadd(src: u16, dst: u16, carry: bool, width: Width) -> Option<(u16, Flags)> {
    let digits = match width {
        Width::Byte => 2,
        Width::Word => 4,
    };
    let mut carry = u16::from(carry);
    let mut result = 0;
    for digit in 0..digits {
        let shift = 4 * digit;
        let (a, b) = ((src >> shift) & 0xF, (dst >> shift) & 0xF);
        if a > 9 || b > 9 {
            return None;
        }
        let mut sum = a + b + carry;
        carry = u16::from(sum > 9);
        if sum > 9 {
            sum -= 10;
        }
        result |= sum << shift;
    }
    let (n, z) = nz(result, width);
    Some((result, Flags { n, z, c: carry != 0, v: None }))
}

/// RRA: shift right, the MSB staying, the LSB into C, and V reset.
/// SLAU144K section 3.4.6.40.
pub(crate) fn rra(value: u16, width: Width) -> (u16, Flags) {
    let value = value & width.mask();
    let result = (value >> 1) | (value & width.sign());
    let (n, z) = nz(result, width);
    (result, Flags { n, z, c: value & 1 != 0, v: Some(false) })
}

/// RRC: shift right, C into the MSB and the LSB into C.
///
/// V is reset. Table 3-12 of SLAU144K marks V as affected, but the
/// description of RRC says "V: Reset", section 3.4.6.41, as does that of
/// SLAU445I, section 4.6.2.41.
pub(crate) fn rrc(value: u16, carry: bool, width: Width) -> (u16, Flags) {
    let value = value & width.mask();
    let result = (value >> 1) | if carry { width.sign() } else { 0 };
    let (n, z) = nz(result, width);
    (result, Flags { n, z, c: value & 1 != 0, v: Some(false) })
}

/// SXT: bit 7 into bits 8 to 15. C is the inverse of Z, and V is reset.
/// SLAU144K section 3.4.6.49.
pub(crate) fn sxt(value: u16) -> (u16, Flags) {
    let result = i16::from(value as u8 as i8) as u16;
    let (n, z) = nz(result, Width::Word);
    (result, Flags { n, z, c: !z, v: Some(false) })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// SLAU144K section 3.4.6.16: 0099h + 0001h is 0100h in BCD.
    #[test]
    fn dadd_carries_from_digit_to_digit() {
        let (result, flags) = dadd(0x0001, 0x0099, false, Width::Word).unwrap();
        assert_eq!(result, 0x0100);
        assert!(!flags.c);
        assert_eq!(flags.v, None);
    }

    /// C is set when the result does not fit: above 99 for a byte.
    #[test]
    fn dadd_sets_carry_above_99_for_a_byte() {
        let (result, flags) = dadd(0x01, 0x99, false, Width::Byte).unwrap();
        assert_eq!((result, flags.c, flags.z), (0x00, true, true));
    }

    /// The carry in counts as a decimal 1.
    #[test]
    fn dadd_adds_the_carry() {
        assert_eq!(dadd(0x0000, 0x0009, true, Width::Word).unwrap().0, 0x0010);
    }

    /// A digit above 9 has no defined result.
    #[test]
    fn dadd_of_a_digit_above_9_is_undefined() {
        assert_eq!(dadd(0x000A, 0x0000, false, Width::Word), None);
    }

    /// SXT of 80h is 0FF80h, negative.
    #[test]
    fn sxt_extends_bit_7() {
        let (result, flags) = sxt(0x1280);
        assert_eq!(result, 0xFF80);
        assert!(flags.n && flags.c && !flags.z);
    }
}
