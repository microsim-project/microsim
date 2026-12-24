//! The 16-bit Thumb instructions (DDI 0403E.e A5.2).

use super::memory::{Access, Then};
use super::{Effect, LR, PC, Raised, SP, Thumb2};
use crate::Size;
use crate::alu::{add_with_carry, condition, flag, sign_extend};

/// The 16-bit Thumb instructions (DDI 0403E.e A5.2).
///
/// The core's own are BX and BLX, CPS, BKPT, SVC, IT and the hints. They
/// may not come here.
///
/// `leave` does what the instruction leaves to the core. Returning the
/// [`Effect`] would be simpler, but makes the Cortex-M4 8 % slower: here the
/// compiler knows at each call which effect it is.
#[expect(clippy::too_many_lines, reason = "one match over the 16-bit Thumb encodings")]
#[inline]
pub(crate) fn execute<C: Thumb2, R>(
    core: &mut C,
    op: u32,
    leave: impl FnOnce(&mut C, Effect) -> Result<R, C::Trap>,
) -> Result<R, C::Trap> {
    let low = |shift: u32| (op >> shift & 7) as usize;
    let (rd, rn) = (low(0), low(3));
    match op >> 11 {
        // LSLS, LSRS and ASRS by an immediate. LSLS #0 is MOVS.
        0b00000..=0b00010 => {
            let value = core.reg(rn);
            let imm = op >> 6 & 0x1F;
            let (result, carry) = match op >> 11 {
                0 if imm == 0 => (value, core.flag(flag::C)),
                0 => (value << imm, value >> (32 - imm) & 1 != 0),
                1 => {
                    let n = if imm == 0 { 32 } else { imm };
                    (if n == 32 { 0 } else { value >> n }, value >> (n - 1) & 1 != 0)
                }
                _ => {
                    let n = if imm == 0 { 32 } else { imm };
                    (((value as i32) >> n.min(31)) as u32, ((value as i32) >> (n - 1)) & 1 != 0)
                }
            };
            core.set_reg(rd, result);
            core.set_nz(result);
            core.set_flag(flag::C, carry);
            leave(core, Effect::Done)
        }
        // ADDS and SUBS with a register or a 3-bit immediate.
        0b00011 => {
            let x = core.reg(rn);
            let y = if op & (1 << 10) != 0 { op >> 6 & 7 } else { core.reg(low(6)) };
            let (result, c, v) = if op & (1 << 9) == 0 {
                add_with_carry(x, y, false)
            } else {
                add_with_carry(x, !y, true)
            };
            core.set_reg(rd, result);
            core.set_nzcv(result, c, v);
            leave(core, Effect::Done)
        }
        // MOVS, CMP, ADDS and SUBS with an 8-bit immediate.
        0b00100..=0b00111 => {
            let d = low(8);
            let imm = op & 0xFF;
            match op >> 11 & 3 {
                0 => {
                    core.set_reg(d, imm);
                    core.set_nz(imm);
                }
                1 => {
                    let (result, c, v) = add_with_carry(core.reg(d), !imm, true);
                    core.set_nzcv(result, c, v);
                }
                2 => {
                    let (result, c, v) = add_with_carry(core.reg(d), imm, false);
                    core.set_reg(d, result);
                    core.set_nzcv(result, c, v);
                }
                _ => {
                    let (result, c, v) = add_with_carry(core.reg(d), !imm, true);
                    core.set_reg(d, result);
                    core.set_nzcv(result, c, v);
                }
            }
            leave(core, Effect::Done)
        }
        0b01000 if op & (1 << 10) == 0 => {
            data_processing(core, op, rd, rn);
            leave(core, Effect::Done)
        }
        0b01000 => special_data(core, op, leave),
        // LDR (literal).
        0b01001 => {
            let addr = (core.reg(PC) & !3).wrapping_add((op & 0xFF) * 4);
            leave(core, Effect::Access(Access::load(low(8), addr, Size::Word, None)))
        }
        // Loads and stores with a register offset.
        0b01010 | 0b01011 => {
            let addr = core.reg(rn).wrapping_add(core.reg(low(6)));
            let value = core.reg(rd);
            let load = |size, sign| Access::load(rd, addr, size, sign);
            let access = match op >> 9 & 7 {
                0 => Access::store(addr, Size::Word, value),
                1 => Access::store(addr, Size::Half, value),
                2 => Access::store(addr, Size::Byte, value),
                3 => load(Size::Byte, Some(8)),
                4 => load(Size::Word, None),
                5 => load(Size::Half, None),
                6 => load(Size::Byte, None),
                _ => load(Size::Half, Some(16)),
            };
            leave(core, Effect::Access(access))
        }
        // Loads and stores with an immediate offset.
        0b01100..=0b10001 => {
            let imm = op >> 6 & 0x1F;
            let (size, scale) = match op >> 11 {
                0b01100 | 0b01101 => (Size::Word, 4),
                0b01110 | 0b01111 => (Size::Byte, 1),
                _ => (Size::Half, 2),
            };
            let addr = core.reg(rn).wrapping_add(imm * scale);
            let access = if op & (1 << 11) != 0 {
                Access::load(rd, addr, size, None)
            } else {
                Access::store(addr, size, core.reg(rd))
            };
            leave(core, Effect::Access(access))
        }
        // LDR and STR relative to SP.
        0b10010 | 0b10011 => {
            let t = low(8);
            let addr = core.reg(SP).wrapping_add((op & 0xFF) * 4);
            let access = if op & (1 << 11) != 0 {
                Access::load(t, addr, Size::Word, None)
            } else {
                Access::store(addr, Size::Word, core.reg(t))
            };
            leave(core, Effect::Access(access))
        }
        // ADR, and ADD Rd, SP, #imm.
        0b10100 => {
            core.set_reg(low(8), (core.reg(PC) & !3).wrapping_add((op & 0xFF) * 4));
            leave(core, Effect::Done)
        }
        0b10101 => {
            core.set_reg(low(8), core.reg(SP).wrapping_add((op & 0xFF) * 4));
            leave(core, Effect::Done)
        }
        0b10110 | 0b10111 => miscellaneous(core, op, leave),
        // STM and LDM, always incrementing after.
        0b11000 | 0b11001 => {
            let n = low(8);
            let list = op & 0xFF;
            if list == 0 {
                return Err(core.unpredictable("LDM or STM with no registers"));
            }
            let count = list.count_ones();
            let base = core.reg(n);
            let load = op & (1 << 11) != 0;
            if !load && list & (1 << n) != 0 && list & ((1 << n) - 1) != 0 {
                return Err(
                    core.unpredictable("STM that stores its base register, not as the lowest")
                );
            }
            check_multiple(core, base)?;
            let then = if !load || list & (1 << n) == 0 {
                Then::SetReg(n, base.wrapping_add(4 * count))
            } else {
                Then::Nothing
            };
            leave(core, Effect::Access(Access::Multiple { load, list, addr: base, cycle: 1, then }))
        }
        // Conditional branch, and UDF.
        0b11010 | 0b11011 => match op >> 8 & 0xF {
            0b1110 => Err(core.undefined()),
            0b1111 => unreachable!("SVC is the core's own"),
            cond => {
                if condition(core.apsr(), cond) {
                    core.branch_to(core.reg(PC).wrapping_add(sign_extend(op & 0xFF, 8) << 1));
                    leave(core, Effect::Branched)
                } else {
                    leave(core, Effect::Done)
                }
            }
        },
        // B.
        0b11100 => {
            core.branch_to(core.reg(PC).wrapping_add(sign_extend(op & 0x7FF, 11) << 1));
            leave(core, Effect::Branched)
        }
        _ => unreachable!("32-bit instructions are decoded elsewhere"),
    }
}

/// LDM, STM, PUSH, POP, LDRD and STRD must be word aligned, or raise
/// an UNALIGNED UsageFault (DDI 0403E.e A3.2.1).
pub(crate) fn check_multiple<C: Thumb2>(core: &C, addr: u32) -> Result<(), C::Trap> {
    if addr & 3 != 0 {
        return Err(core.raise(Raised::Unaligned, "an unaligned load or store multiple or dual"));
    }
    Ok(())
}

/// The sixteen operations of the form `OPS Rdn, Rm` (DDI 0403E.e A5.2.2).
fn data_processing<C: Thumb2>(core: &mut C, op: u32, d: usize, m: usize) {
    let (x, y) = (core.reg(d), core.reg(m));
    let carry_in = core.flag(flag::C);
    // Shifts by a register use its bottom byte.
    let amount = y & 0xFF;
    let shift = |result: u32, carry: bool, core: &mut C| {
        core.set_reg(d, result);
        core.set_nz(result);
        core.set_flag(flag::C, carry);
    };
    match op >> 6 & 0xF {
        0x0 | 0x1 | 0xC | 0xE | 0xF => {
            let result = match op >> 6 & 0xF {
                0x0 => x & y,
                0x1 => x ^ y,
                0xC => x | y,
                0xE => x & !y,
                _ => !y,
            };
            core.set_reg(d, result);
            core.set_nz(result);
        }
        0x2 => match amount {
            0 => shift(x, carry_in, core),
            1..=31 => shift(x << amount, x >> (32 - amount) & 1 != 0, core),
            32 => shift(0, x & 1 != 0, core),
            _ => shift(0, false, core),
        },
        0x3 => match amount {
            0 => shift(x, carry_in, core),
            1..=31 => shift(x >> amount, x >> (amount - 1) & 1 != 0, core),
            32 => shift(0, x >> 31 != 0, core),
            _ => shift(0, false, core),
        },
        0x4 => match amount {
            0 => shift(x, carry_in, core),
            1..=31 => {
                shift(((x as i32) >> amount) as u32, ((x as i32) >> (amount - 1)) & 1 != 0, core);
            }
            _ => shift(((x as i32) >> 31) as u32, x >> 31 != 0, core),
        },
        0x7 => {
            if amount == 0 {
                shift(x, carry_in, core);
            } else {
                let result = x.rotate_right(amount % 32);
                shift(result, result >> 31 != 0, core);
            }
        }
        0x5 | 0x6 | 0x9 | 0xA | 0xB => {
            let (a, b, c) = match op >> 6 & 0xF {
                0x5 => (x, y, carry_in),
                0x6 => (x, !y, carry_in),
                0x9 => (!y, 0, true), // RSBS Rd, Rn, #0, with Rn in the Rm field
                0xA => (x, !y, true),
                _ => (x, y, false),
            };
            let (result, c, v) = add_with_carry(a, b, c);
            if !matches!(op >> 6 & 0xF, 0xA | 0xB) {
                core.set_reg(d, result);
            }
            core.set_nzcv(result, c, v);
        }
        0x8 => core.set_nz(x & y),
        _ => {
            // MULS Rdm, Rn, Rdm: C and V are left as they are.
            let result = x.wrapping_mul(y);
            core.set_reg(d, result);
            core.set_nz(result);
        }
    }
}

/// ADD, CMP and MOV with high registers (DDI 0403E.e A5.2.3).
fn special_data<C: Thumb2, R>(
    core: &mut C,
    op: u32,
    leave: impl FnOnce(&mut C, Effect) -> Result<R, C::Trap>,
) -> Result<R, C::Trap> {
    let dn = ((op >> 4 & 8) | (op & 7)) as usize;
    let m = (op >> 3 & 0xF) as usize;
    match op >> 8 & 3 {
        0 => {
            if dn == PC && m == PC {
                return Err(core.unpredictable("ADD PC, PC"));
            }
            let result = core.reg(dn).wrapping_add(core.reg(m));
            if dn == PC {
                core.branch_to(result);
                return leave(core, Effect::Branched);
            }
            core.set_reg(dn, result);
        }
        1 => {
            if (dn < 8 && m < 8) || dn == PC || m == PC {
                return Err(core.unpredictable("CMP with two low registers, or with PC"));
            }
            let (result, c, v) = add_with_carry(core.reg(dn), !core.reg(m), true);
            core.set_nzcv(result, c, v);
        }
        2 => {
            let value = core.reg(m);
            if dn == PC {
                core.branch_to(value);
                return leave(core, Effect::Branched);
            }
            core.set_reg(dn, value);
        }
        _ => unreachable!("BX and BLX are the core's own"),
    }
    leave(core, Effect::Done)
}

/// The miscellaneous 16-bit instructions (DDI 0403E.e A5.2.5 table A5-6).
fn miscellaneous<C: Thumb2, R>(
    core: &mut C,
    op: u32,
    leave: impl FnOnce(&mut C, Effect) -> Result<R, C::Trap>,
) -> Result<R, C::Trap> {
    let (d, m) = ((op & 7) as usize, (op >> 3 & 7) as usize);
    match op >> 8 & 0xF {
        // ADD SP, SP, #imm and SUB SP, SP, #imm.
        0b0000 => {
            let imm = (op & 0x7F) * 4;
            let sp = if op & 0x80 == 0 {
                core.reg(SP).wrapping_add(imm)
            } else {
                core.reg(SP).wrapping_sub(imm)
            };
            core.set_reg(SP, sp);
            leave(core, Effect::Done)
        }
        // CBZ and CBNZ (DDI 0403E.e A7.7.21).
        0b0001 | 0b0011 | 0b1001 | 0b1011 => {
            let offset = (op >> 9 & 1) << 6 | (op >> 3 & 0x1F) << 1;
            let nonzero = op & (1 << 11) != 0;
            if nonzero == (core.reg(d) != 0) {
                core.branch_to(core.reg(PC).wrapping_add(offset));
                leave(core, Effect::Branched)
            } else {
                leave(core, Effect::Done)
            }
        }
        // SXTH, SXTB, UXTH, UXTB.
        0b0010 => {
            let value = core.reg(m);
            core.set_reg(
                d,
                match op >> 6 & 3 {
                    0 => sign_extend(value & 0xFFFF, 16),
                    1 => sign_extend(value & 0xFF, 8),
                    2 => value & 0xFFFF,
                    _ => value & 0xFF,
                },
            );
            leave(core, Effect::Done)
        }
        // PUSH.
        0b0100 | 0b0101 => {
            let list = (op & 0xFF) | (op >> 8 & 1) << LR;
            if list == 0 {
                return Err(core.unpredictable("PUSH with no registers"));
            }
            let count = list.count_ones();
            let start = core.reg(SP).wrapping_sub(4 * count);
            check_multiple(core, start)?;
            let then = Then::SetReg(SP, start);
            leave(
                core,
                Effect::Access(Access::Multiple { load: false, list, addr: start, cycle: 1, then }),
            )
        }
        // REV, REV16, REVSH.
        0b1010 if op >> 6 & 3 != 2 => {
            let value = core.reg(m);
            core.set_reg(
                d,
                match op >> 6 & 3 {
                    0 => value.swap_bytes(),
                    1 => (value & 0xFF00_FF00) >> 8 | (value & 0x00FF_00FF) << 8,
                    _ => sign_extend((value & 0xFF) << 8 | (value >> 8 & 0xFF), 16),
                },
            );
            leave(core, Effect::Done)
        }
        // POP.
        0b1100 | 0b1101 => {
            let list = (op & 0xFF) | (op >> 8 & 1) << PC;
            if list == 0 {
                return Err(core.unpredictable("POP with no registers"));
            }
            let count = list.count_ones();
            let addr = core.reg(SP);
            check_multiple(core, addr)?;
            let then = Then::SetReg(SP, addr.wrapping_add(4 * count));
            leave(core, Effect::Access(Access::Multiple { load: true, list, addr, cycle: 1, then }))
        }
        0b0110 | 0b1110 | 0b1111 => unreachable!("CPS, BKPT, IT and hints are the core's own"),
        _ => Err(core.undefined()),
    }
}
