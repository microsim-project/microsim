//! The floating-point extension's data processing, loads and stores, and
//! the transfers between its registers and the core registers (DDI 0403E.e
//! A6.4 to A6.7).
//!
//! The core checks first that it has the FPU and that CPACR permits it.

use microsim_core::ComponentFault;

use super::memory::{Access, Then};
use super::{PC, Raised, SP, Thumb2};
use crate::softfloat::{self, Fp, Rounding};

/// FPSCR's fields: N, Z, C and V, AHP, DN, FZ and RMode, IDC, and the
/// other cumulative exception flags (DDI 0403E.e A2.5.3). The rest is
/// reserved.
const FPSCR_FIELDS: u32 = 0xF7C0_009F;

/// The S registers from `first`, `count` of them, as a list for
/// [`Access::Float`].
fn s_list(first: u32, count: u32) -> u32 {
    (((1u64 << count) - 1) << first) as u32
}

/// The first S register of the double-precision register `D<n>`. There
/// are only D0 to D15: D[] makes the others UNDEFINED (DDI 0403E.e
/// A2.5.2).
fn d_register<C: Thumb2>(core: &C, n: u32) -> Result<usize, C::Trap> {
    if n >= 16 {
        return Err(core.undefined());
    }
    Ok(2 * n as usize)
}

/// VLDR, VSTR, VLDM, VSTM, VPUSH and VPOP (DDI 0403E.e A6.5 table A6-7,
/// A7.7.235, A7.7.236, A7.7.251, A7.7.252, A7.7.258 and A7.7.259).
/// VPUSH and VPOP are VSTMDB and VLDMIA with SP and writeback. Their
/// addresses must be word-aligned (A3.2.1).
pub(crate) fn load_or_store<C: Thumb2>(
    core: &mut C,
    op1: u32,
    op2: u32,
) -> Result<Access, C::Trap> {
    let (index, up) = (op1 & 0x100 != 0, op1 & 0x80 != 0);
    let (writeback, load) = (op1 & 0x20 != 0, op1 & 0x10 != 0);
    let n = (op1 & 0xF) as usize;
    let double = op2 & 0x100 != 0;
    let (d, vd) = (op1 >> 6 & 1, op2 >> 12 & 0xF);
    let imm8 = op2 & 0xFF;
    // Sd is Vd:D, Dd D:Vd (A6.3 table A6-4).
    let first = if double { d << 4 | vd } else { vd << 1 | d };
    if index && !writeback {
        // VLDR and VSTR. Only VLDR may load relative to the PC.
        if !load && n == PC {
            return Err(core.unpredictable("VSTR with PC as its base"));
        }
        let base = if n == PC { core.reg(PC) & !3 } else { core.reg(n) };
        let offset = imm8 << 2;
        let addr = if up { base.wrapping_add(offset) } else { base.wrapping_sub(offset) };
        core.fp_begin()?;
        let (first, words) =
            if double { (d_register(core, first)?, 2) } else { (first as usize, 1) };
        fp_aligned_check(core, addr)?;
        let list = s_list(first as u32, words);
        return Ok(Access::Float { load, list, addr, cycle: 1, then: Then::Nothing });
    }
    // The rest are VLDM and VSTM, increment after, with or without
    // writeback, or decrement before, with it.
    if index == up {
        return Err(core.undefined());
    }
    // VPUSH and VPOP of D registers take imm8 DIV 2 of them, and move SP
    // by imm8 words even where it is odd. VLDM and VSTM with an odd imm8
    // are FLDMX and FSTMX.
    let push_or_pop = n == SP && writeback && load == up;
    if double && imm8 & 1 != 0 && !push_or_pop {
        return Err(core.unsupported("FLDMX and FSTMX, which are not modelled yet"));
    }
    if n == PC {
        return Err(core.unpredictable("VLDM or VSTM with PC as its base"));
    }
    let (first, words) = if double { (2 * first, imm8 & !1) } else { (first, imm8) };
    if words == 0 || words > 32 || first + words > 32 {
        return Err(core.unpredictable("VLDM or VSTM of no registers, or past the last"));
    }
    core.fp_begin()?;
    let base = core.reg(n);
    let size = 4 * imm8;
    let addr = if up { base } else { base.wrapping_sub(size) };
    fp_aligned_check(core, addr)?;
    let then = match (writeback, up) {
        (false, _) => Then::Nothing,
        (true, true) => Then::SetReg(n, base.wrapping_add(size)),
        (true, false) => Then::SetReg(n, addr),
    };
    Ok(Access::Float { load, list: s_list(first, words), addr, cycle: 1, then })
}

/// The loads and stores of the floating-point extension fault on an
/// address that is not word-aligned, whatever CCR.UNALIGN_TRP says
/// (DDI 0403E.e A3.2.1).
fn fp_aligned_check<C: Thumb2>(core: &C, addr: u32) -> Result<(), C::Trap> {
    if addr & 3 != 0 {
        return Err(core.raise(Raised::Unaligned, "an unaligned floating-point load or store"));
    }
    Ok(())
}

/// VMOV between a core register and an S register, or half of a D
/// register, VMRS and VMSR (DDI 0403E.e A6.6 table A6-8, A7.7.241 to
/// A7.7.243, A7.7.246 and A7.7.247).
pub(crate) fn transfer32<C: Thumb2>(core: &mut C, op1: u32, op2: u32) -> Result<(), C::Trap> {
    let to_core = op1 & 0x10 != 0;
    let (c, a, b) = (op2 & 0x100 != 0, op1 >> 5 & 7, op2 >> 5 & 3);
    let t = (op2 >> 12 & 0xF) as usize;
    let v = op1 & 0xF;
    // Bits [3:0] of the second halfword are (0) in all of them.
    let zeros = op2 & 0xF != 0;
    match (c, a) {
        // VMOV between a core register and Vn:N.
        (false, 0b000) => {
            if zeros || b != 0 {
                return Err(core.unpredictable("VMOV with a (0) bit set"));
            }
            if t == SP || t == PC {
                return Err(core.unpredictable("VMOV with SP or PC"));
            }
            core.fp_begin()?;
            let n = (v << 1 | op2 >> 7 & 1) as usize;
            if to_core {
                let value = core.s()[n];
                core.reg_set(t, value);
            } else {
                core.s()[n] = core.reg(t);
            }
        }
        // VMRS and VMSR, of FPSCR, the only register there is (B1.6.2
        // table B1-10).
        (false, 0b111) => {
            if zeros || op2 >> 5 & 7 != 0 || v != 0b0001 {
                return Err(core.unpredictable("VMRS or VMSR with a (0) or (1) bit wrong"));
            }
            if t == SP || !to_core && t == PC {
                return Err(core.unpredictable("VMRS or VMSR with SP or PC"));
            }
            core.fp_begin()?;
            if !to_core {
                let value = core.reg(t);
                if value & !FPSCR_FIELDS != 0 {
                    return Err(ComponentFault::Unmodelled { what: "FPSCR's reserved bits" }.into());
                }
                *core.fpscr() = value;
            } else if t == PC {
                // APSR_nzcv: the flags of FPSCR.
                let flags = *core.fpscr() & 0xF000_0000;
                let apsr = core.apsr_mut();
                *apsr = *apsr & !0xF000_0000 | flags;
            } else {
                let value = *core.fpscr();
                core.reg_set(t, value);
            }
        }
        // VMOV between a core register and half of D:Vd, H being bit 0
        // of op1's A.
        (true, 0b000 | 0b001) if b == 0 => {
            if zeros {
                return Err(core.unpredictable("VMOV with a (0) bit set"));
            }
            if t == SP || t == PC {
                return Err(core.unpredictable("VMOV with SP or PC"));
            }
            core.fp_begin()?;
            let n = d_register(core, op2 >> 3 & 0x10 | v)? + (a & 1) as usize;
            if to_core {
                let value = core.s()[n];
                core.reg_set(t, value);
            } else {
                core.s()[n] = core.reg(t);
            }
        }
        _ => return Err(core.undefined()),
    }
    Ok(())
}

/// VMOV between two core registers and two S registers or a D register
/// (DDI 0403E.e A6.7 table A6-9, A7.7.244 and A7.7.245).
pub(crate) fn transfer64<C: Thumb2>(core: &mut C, op1: u32, op2: u32) -> Result<(), C::Trap> {
    if op2 & 0xD0 != 0x10 {
        return Err(core.undefined());
    }
    let to_core = op1 & 0x10 != 0;
    let double = op2 & 0x100 != 0;
    let (t, t2) = ((op2 >> 12 & 0xF) as usize, (op1 & 0xF) as usize);
    let (m, vm) = (op2 >> 5 & 1, op2 & 0xF);
    if t == SP || t == PC || t2 == SP || t2 == PC || to_core && t == t2 {
        return Err(core.unpredictable("VMOV with SP or PC, or into one register twice"));
    }
    // Sm is Vm:M, and its pair the next one, which must exist.
    if !double && (vm << 1 | m) == 31 {
        return Err(core.unpredictable("VMOV of S31 and the register after it"));
    }
    core.fp_begin()?;
    let first = if double { d_register(core, m << 4 | vm)? } else { (vm << 1 | m) as usize };
    if to_core {
        let (low, high) = (core.s()[first], core.s()[first + 1]);
        core.reg_set(t, low);
        core.reg_set(t2, high);
    } else {
        core.s()[first] = core.reg(t);
        core.s()[first + 1] = core.reg(t2);
    }
    Ok(())
}

/// How long a data-processing instruction takes, in the classes of 100166
/// 0001-04 table 7-1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Timing {
    /// One cycle: most of them.
    Single,
    /// The multiplies that accumulate, fused or not.
    Accumulate,
    /// VDIV and VSQRT.
    DivideOrRoot,
}

/// A data-processing instruction of FPv4-SP, single precision only (DDI
/// 0403E.e A6.4 table A6-5). Operands are S registers, `Sd` being Vd:D,
/// `Sn` Vn:N and `Sm` Vm:M (A6.3 table A6-4). The flags that the
/// arithmetic raises accumulate in FPSCR.
pub(crate) fn data_processing<C: Thumb2>(
    core: &mut C,
    op1: u32,
    op2: u32,
) -> Result<Timing, C::Trap> {
    // sz selects double precision, which FPv4-SP does not have.
    if op2 & 0x100 != 0 {
        return Err(core.undefined());
    }
    let d = ((op2 >> 12 & 0xF) << 1 | op1 >> 6 & 1) as usize;
    let n = ((op1 & 0xF) << 1 | op2 >> 7 & 1) as usize;
    let m = ((op2 & 0xF) << 1 | op2 >> 5 & 1) as usize;
    let op = op2 >> 6 & 1 != 0;
    // opc1 without D.
    let opc1 = op1 >> 4 & 0b1011;
    if opc1 == 0b1000 && op {
        return Err(core.undefined());
    }
    if opc1 == 0b1011 {
        return other(core, op1, op2, d, m);
    }
    core.fp_begin()?;
    let (sd, sn, sm) = (core.s()[d], core.s()[n], core.s()[m]);
    let mut fp = Fp::new(*core.fpscr());
    let (result, timing) = match (opc1, op) {
        // VMLA and VMLS (A7.7.238).
        (0b0000, _) => {
            let product = fp.mul(sn, sm);
            let addend = if op { softfloat::neg(product) } else { product };
            (fp.add(sd, addend), Timing::Accumulate)
        }
        // VNMLS and VNMLA (A7.7.250).
        (0b0001, _) => {
            let product = fp.mul(sn, sm);
            let addend = if op { softfloat::neg(product) } else { product };
            (fp.add(softfloat::neg(sd), addend), Timing::Accumulate)
        }
        // VMUL and VNMUL (A7.7.248 and A7.7.250).
        (0b0010, false) => (fp.mul(sn, sm), Timing::Single),
        (0b0010, true) => (softfloat::neg(fp.mul(sn, sm)), Timing::Single),
        // VADD and VSUB (A7.7.225 and A7.7.260).
        (0b0011, false) => (fp.add(sn, sm), Timing::Single),
        (0b0011, true) => (fp.sub(sn, sm), Timing::Single),
        // VDIV (A7.7.232).
        (0b1000, _) => (fp.div(sn, sm), Timing::DivideOrRoot),
        // VFNMS and VFNMA, and VFMA and VFMS (A7.7.233 and A7.7.234).
        (0b1001 | 0b1010, _) => {
            let addend = if opc1 == 0b1001 { softfloat::neg(sd) } else { sd };
            let sn = if op { softfloat::neg(sn) } else { sn };
            (fp.mul_add(addend, sn, sm), Timing::Accumulate)
        }
        _ => unreachable!("opc1 is one of the above"),
    };
    core.s()[d] = result;
    *core.fpscr() |= fp.flags;
    Ok(timing)
}

/// The data-processing instructions with opc1 1x11: VMOV of an immediate
/// or a register, VABS, VNEG, VSQRT, VCMP and the conversions (DDI 0403E.e
/// A6.4 table A6-5).
fn other<C: Thumb2>(
    core: &mut C,
    op1: u32,
    op2: u32,
    d: usize,
    m: usize,
) -> Result<Timing, C::Trap> {
    let opc2 = op1 & 0xF;
    let opc3 = op2 >> 6 & 3;
    // VMOV (immediate) (A7.7.239), with opc3 x0.
    if opc3 & 1 == 0 {
        if op2 & 0xA0 != 0 {
            return Err(core.unpredictable("VMOV (immediate) with a (0) bit set"));
        }
        core.fp_begin()?;
        core.s()[d] = softfloat::expand_imm(opc2 << 4 | op2 & 0xF);
        return Ok(Timing::Single);
    }
    let top = op2 & 0x80 != 0;
    match opc2 {
        0b0000 | 0b0001 | 0b0010 | 0b0011 | 0b0100 | 0b0101 | 0b1000 | 0b1010..=0b1111 => {}
        // VRINTR, VRINTZ, VRINTX and VCVT between double and single
        // precision are FPv5's, and 0b1001 is unallocated.
        _ => return Err(core.undefined()),
    }
    if opc2 == 0b0101 && op2 & 0x2F != 0 {
        return Err(core.unpredictable("VCMP with #0.0 and a (0) bit set"));
    }
    let frac_bits = match opc2 {
        0b1010 | 0b1011 | 0b1110 | 0b1111 => {
            let size = if top { 32 } else { 16 };
            let bits = (op2 & 0xF) << 1 | op2 >> 5 & 1;
            if bits > size {
                return Err(core.unpredictable("VCVT with more fraction bits than its size"));
            }
            size - bits
        }
        _ => 0,
    };
    core.fp_begin()?;
    let mut fp = Fp::new(*core.fpscr());
    let (sd, sm) = (core.s()[d], core.s()[m]);
    let (result, timing) = match opc2 {
        // VMOV (register) and VABS (A7.7.240 and A7.7.224).
        0b0000 => (if top { softfloat::abs(sm) } else { sm }, Timing::Single),
        // VNEG and VSQRT (A7.7.249 and A7.7.257).
        0b0001 if !top => (softfloat::neg(sm), Timing::Single),
        0b0001 => (fp.sqrt(sm), Timing::DivideOrRoot),
        // VCVTB and VCVTT (A7.7.231), T selecting the top half.
        0b0010 | 0b0011 => {
            let low = if top { 16 } else { 0 };
            let result = if opc2 & 1 == 0 {
                fp.half_to_single(sm >> low & 0xFFFF)
            } else {
                sd & !(0xFFFF << low) | fp.single_to_half(sm) << low
            };
            (result, Timing::Single)
        }
        // VCMP and VCMPE (A7.7.226), E being bit 7.
        0b0100 | 0b0101 => {
            let operand = if opc2 & 1 == 0 { sm } else { 0 };
            let flags = fp.compare(sd, operand, top);
            let fpscr = core.fpscr();
            *fpscr = *fpscr & !0xF000_0000 | flags | fp.flags;
            return Ok(Timing::Single);
        }
        // VCVT from a 32-bit integer (A7.7.228), signed with op set.
        0b1000 => (fp.fixed_to_fp(sm, 32, 0, !top, false), Timing::Single),
        // VCVT and VCVTR to a 32-bit integer (A7.7.228), unsigned with
        // opc2<0> clear, rounding towards zero with op set.
        0b1100 | 0b1101 => (fp.fp_to_fixed(sm, 32, 0, opc2 & 1 == 0, top), Timing::Single),
        // VCVT between floating point and fixed point (A7.7.229), op being
        // opc2<2>, U opc2<0> and sx bit 7. The fixed-point value is Sd's
        // own, sign- or zero-extended from its size.
        _ => {
            let size = if top { 32 } else { 16 };
            let unsigned = opc2 & 1 != 0;
            let result = if opc2 & 0b100 != 0 {
                let fixed = fp.fp_to_fixed(sd, size, frac_bits, unsigned, true);
                if unsigned || size == 32 { fixed } else { fixed as u16 as i16 as i32 as u32 }
            } else {
                fp.fixed_to_fp(sd, size, frac_bits, unsigned, true)
            };
            (result, Timing::Single)
        }
    };
    core.s()[d] = result;
    *core.fpscr() |= fp.flags;
    Ok(timing)
}

/// A data-processing instruction of FPv5-SP: those of FPv4-SP, and the ones
/// it adds (DDI 0553B.z section C2.3.1.1.3). FPv5 has single precision only
/// here, as the Cortex-M33 does.
pub(crate) fn v5_data_processing<C: Thumb2>(
    core: &mut C,
    op1: u32,
    op2: u32,
) -> Result<Timing, C::Trap> {
    let (vd, vn, vm) = (op2 >> 12 & 0xF, op1 & 0xF, op2 & 0xF);
    let d = (vd << 1 | op1 >> 6 & 1) as usize;
    let n = (vn << 1 | op2 >> 7 & 1) as usize;
    let m = (vm << 1 | op2 >> 5 & 1) as usize;
    let (op, top) = (op2 & 0x40 != 0, op2 & 0x80 != 0);
    let opc1 = op1 >> 4 & 0b1011;
    // Bit 12 of op1 selects the instructions that have no condition.
    let unconditional = op1 & 0x1000 != 0;
    let rounds = !unconditional && opc1 == 0b1011 && op && matches!(vn, 0b0110 | 0b0111);
    if !unconditional && !rounds {
        return data_processing(core, op1, op2);
    }
    // sz selects double precision.
    if op2 & 0x100 != 0 {
        return Err(core.undefined());
    }
    let directed = match vn & 3 {
        0b00 => Rounding::NearestAway,
        0b01 => Rounding::Nearest,
        0b10 => Rounding::Plus,
        _ => Rounding::Minus,
    };
    let operation: fn(&mut Fp, u32, u32, Rounding) -> u32 = match (unconditional, opc1) {
        // VRINTR, VRINTZ and VRINTX (C2.4.460 to C2.4.462).
        (false, _) => match (vn, top) {
            (0b0110, false) => |fp, _, sm, _| fp.round_int(sm, None, false),
            (0b0110, true) => |fp, _, sm, _| fp.round_int(sm, Some(Rounding::Zero), false),
            (_, false) => |fp, _, sm, _| fp.round_int(sm, None, true),
            // VCVT between double and single precision.
            (_, true) => return Err(core.undefined()),
        },
        // VSEL (C2.4.471), which only moves the bits.
        (true, 0b0000..=0b0011) if !op => {
            let apsr = core.apsr();
            let flag = |bit: u32| apsr >> bit & 1 != 0;
            let (negative, zero, overflow) = (flag(31), flag(30), flag(28));
            let holds = match opc1 {
                0b00 => zero,
                0b01 => overflow,
                0b10 => negative == overflow,
                _ => !zero && negative == overflow,
            };
            if holds { |_, sn, _, _| sn } else { |_, _, sm, _| sm }
        }
        // VMAXNM and VMINNM (C2.4.370 and C2.4.375).
        (true, 0b1000) if op => |fp, sn, sm, _| fp.min_num(sn, sm),
        (true, 0b1000) => |fp, sn, sm, _| fp.max_num(sn, sm),
        // VRINTA, VRINTN, VRINTP and VRINTM (C2.4.456 to C2.4.459).
        (true, 0b1011) if op && !top && vn >> 2 == 0b10 => {
            |fp, _, sm, rounding| fp.round_int(sm, Some(rounding), false)
        }
        // VCVTA, VCVTN, VCVTP and VCVTM (C2.4.331 and C2.4.333 to C2.4.335),
        // signed with bit 7 set.
        (true, 0b1011) if op && vn >> 2 == 0b11 => {
            if top {
                |fp, _, sm, rounding| fp.fp_to_int_directed(sm, false, rounding)
            } else {
                |fp, _, sm, rounding| fp.fp_to_int_directed(sm, true, rounding)
            }
        }
        _ => return Err(core.undefined()),
    };
    core.fp_begin()?;
    let (sn, sm) = (core.s()[n], core.s()[m]);
    let mut fp = Fp::new(*core.fpscr());
    core.s()[d] = operation(&mut fp, sn, sm, directed);
    *core.fpscr() |= fp.flags;
    Ok(Timing::Single)
}
