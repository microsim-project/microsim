//! The floating-point extension's loads and stores, and the transfers
//! between its registers and the core registers (DDI 0403E.e A6.5 to A6.7).
//!
//! The core checks first that it has the FPU and that CPACR permits it.

use microsim_core::ComponentFault;

use super::memory::{Access, Then};
use super::{PC, Raised, SP, Thumb2};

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
        check_fp_aligned(core, addr)?;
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
    check_fp_aligned(core, addr)?;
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
fn check_fp_aligned<C: Thumb2>(core: &C, addr: u32) -> Result<(), C::Trap> {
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
                core.set_reg(t, value);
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
                core.set_reg(t, value);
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
                core.set_reg(t, value);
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
        core.set_reg(t, low);
        core.set_reg(t2, high);
    } else {
        core.s()[first] = core.reg(t);
        core.s()[first + 1] = core.reg(t2);
    }
    Ok(())
}
