//! Arithmetic and condition flags that every Thumb core computes the same
//! way.
//!
//! The pseudocode functions of the ARMv6-M ARM (DDI 0419E) and the ARMv7-M
//! ARM (DDI 0403E.e), chapter A2 and appendix "Pseudocode definition", have
//! the same definitions here.

/// The bit positions of the condition flags in APSR.
pub mod flag {
    pub const N: u32 = 31;
    pub const Z: u32 = 30;
    pub const C: u32 = 29;
    pub const V: u32 = 28;
}

/// `value` sign-extended from its low `bits` bits.
pub(crate) fn sign_extend(value: u32, bits: u32) -> u32 {
    let shift = 32 - bits;
    (((value << shift) as i32) >> shift) as u32
}

/// `x + y + carry`, with the carry and overflow flags: AddWithCarry().
pub(crate) fn add_with_carry(x: u32, y: u32, carry: bool) -> (u32, bool, bool) {
    let unsigned = u64::from(x) + u64::from(y) + u64::from(carry);
    let signed = i64::from(x as i32) + i64::from(y as i32) + i64::from(carry);
    let result = unsigned as u32;
    (result, unsigned >> 32 != 0, i64::from(result as i32) != signed)
}

/// Whether condition `cond` holds for the flags in `apsr`:
/// ConditionPassed(). `0b1110` and `0b1111` always hold.
pub(crate) fn condition(apsr: u32, cond: u32) -> bool {
    let flag = |bit: u32| apsr >> bit & 1 != 0;
    let (n, z, c, v) = (flag(flag::N), flag(flag::Z), flag(flag::C), flag(flag::V));
    let result = match cond >> 1 {
        0 => z,
        1 => c,
        2 => n,
        3 => v,
        4 => c && !z,
        5 => n == v,
        6 => !z && n == v,
        _ => true,
    };
    if cond & 1 != 0 && cond != 0b1111 { !result } else { result }
}
