//! Unit tests of the floating-point extension's data processing: that each
//! instruction does its operation on the registers its encoding names,
//! with FPSCR's controls and flags, in the cycles of its class. The
//! arithmetic itself has its own tests in `softfloat`.
//!
//! Encodings are from DDI 0403E.e A6.4 table A6-5 and A7.7, and cycles
//! from 100166 0001-04 table 7-1.

use super::*;

const CPACR: u32 = 0xE000_ED88;
const FPCCR: u32 = 0xE000_EF34;
const FPDSCR: u32 = 0xE000_EF3C;

const IOC: u32 = 1 << 0;
const DZC: u32 = 1 << 1;
const IXC: u32 = 1 << 4;
const IDC: u32 = 1 << 7;
const FZ: u32 = 1 << 24;
const DN: u32 = 1 << 25;
const RZ: u32 = 3 << 22;
const RP: u32 = 1 << 22;

fn enable_fpu(m: &mut M4) {
    m.cpu.scs.write(CPACR - scs::BASE, Size::Word, 0x00F0_0000, 0, 0).unwrap();
}

/// The bits of `x`.
fn f(x: f32) -> u32 {
    x.to_bits()
}

/// The FPU with S0 to S7 set to `s` and FPSCR to `fpscr`. FPCCR.ASPEN is
/// clear, so that the first instruction keeps FPSCR's controls.
fn with(s: [f32; 8], fpscr: u32) -> impl FnOnce(&mut M4) {
    move |m: &mut M4| {
        m.cpu.scs.write(FPCCR - scs::BASE, Size::Word, 0, 0, 0).unwrap();
        enable_fpu(m);
        for (i, x) in s.into_iter().enumerate() {
            m.cpu.s[i] = f(x);
        }
        m.cpu.fpscr = fpscr;
    }
}

/// Each data-processing instruction takes the cycles of table 7-1: 14 for
/// VDIV and VSQRT, 3 for the multiplies that accumulate, fused or not,
/// and 1 for the rest.
///
/// 100166 0001-04 table 7-1.
#[test]
fn fp_data_processing_takes_the_cycles_of_table_7_1() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            vadd.f32 s0, s1, s2
            vsub.f32 s0, s1, s2
            vmul.f32 s0, s1, s2
            vnmul.f32 s0, s1, s2
            vdiv.f32 s0, s1, s2
            vsqrt.f32 s0, s1
            vmla.f32 s0, s1, s2
            vmls.f32 s0, s1, s2
            vnmla.f32 s0, s1, s2
            vnmls.f32 s0, s1, s2
            vfma.f32 s0, s1, s2
            vfms.f32 s0, s1, s2
            vfnma.f32 s0, s1, s2
            vfnms.f32 s0, s1, s2
            vabs.f32 s0, s1
            vneg.f32 s0, s1
            vmov.f32 s0, s1
            vmov.f32 s0, #1.0
            vcmp.f32 s0, s1
            vcmpe.f32 s0, #0.0
            vcvt.s32.f32 s0, s1
            vcvt.f32.u32 s0, s1
            vcvt.s16.f32 s0, s0, #8
            vcvtb.f16.f32 s0, s1
        "
    ));
    let setup = with([1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0);
    let expected = [1, 1, 1, 1, 14, 14, 3, 3, 3, 3, 3, 3, 3, 3, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1];
    assert_eq!(cycles(&program, setup), expected);
}

/// VADD, VSUB, VMUL, VNMUL, VDIV and VSQRT write Sd from Sn and Sm, any of
/// S0 to S31.
///
/// DDI 0403E.e A7.7.225, A7.7.260, A7.7.248, A7.7.250, A7.7.232 and
/// A7.7.257.
#[test]
fn the_arithmetic_instructions_write_their_destinations() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            vadd.f32 s8, s1, s2
            vsub.f32 s9, s1, s2
            vmul.f32 s10, s1, s2
            vnmul.f32 s11, s1, s2
            vdiv.f32 s12, s1, s2
            vsqrt.f32 s13, s3
            vadd.f32 s31, s10, s10
            vadd.f32 s14, s31, s31
        "
    ));
    let m = run(&program, with([0.0, 1.5, 4.0, 2.25, 0.0, 0.0, 0.0, 0.0], 0));
    let s = m.cpu.s.map(f32::from_bits);
    assert_eq!(s[8..15], [5.5, -2.5, 6.0, -6.0, 0.375, 1.5, 24.0]);
    assert_eq!(s[31], 12.0);
    assert_eq!(m.cpu.fpscr, 0);
}

/// The multiplies that accumulate take Sd as the addend: VMLA adds the
/// product, VMLS subtracts it, VNMLA and VNMLS negate Sd first and VNMLA
/// the product too. VFMA, VFMS, VFNMA and VFNMS do the same, fused.
///
/// DDI 0403E.e A7.7.233, A7.7.234, A7.7.238 and A7.7.250.
#[test]
fn the_multiplies_that_accumulate_add_to_their_destination() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            vmov.f32 s8, s0
            vmla.f32 s8, s1, s2
            vmov.f32 s9, s0
            vmls.f32 s9, s1, s2
            vmov.f32 s10, s0
            vnmla.f32 s10, s1, s2
            vmov.f32 s11, s0
            vnmls.f32 s11, s1, s2
            vmov.f32 s12, s0
            vfma.f32 s12, s1, s2
            vmov.f32 s13, s0
            vfms.f32 s13, s1, s2
            vmov.f32 s14, s0
            vfnma.f32 s14, s1, s2
            vmov.f32 s15, s0
            vfnms.f32 s15, s1, s2
        "
    ));
    let m = run(&program, with([1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0));
    let s = m.cpu.s.map(f32::from_bits);
    assert_eq!(s[8..16], [7.0, -5.0, -7.0, 5.0, 7.0, -5.0, -7.0, 5.0]);
}

/// VMLA rounds the product and then the sum, and VFMA rounds only once:
/// (1 + 2^-12)^2 - (1 + 2^-11) is 0 for VMLA and 2^-24 for VFMA.
///
/// DDI 0403E.e A7.7.233 and A7.7.238.
#[test]
fn vfma_rounds_once_where_vmla_rounds_twice() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        ".fpu fpv4-sp-d16\n vmov.f32 s3, s0\n vmla.f32 s0, s1, s1\n vfma.f32 s3, s1, s1"
    ));
    let a = 1.0 + 2f32.powi(-12);
    let c = -(1.0 + 2f32.powi(-11));
    let m = run(&program, with([c, a, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0));
    assert_eq!((m.cpu.s[0], m.cpu.s[3]), (0, f(2f32.powi(-24))));
    // VMLA's product was inexact, VFMA's sum was not.
    assert_eq!(m.cpu.fpscr, IXC);
}

/// The flags accumulate in FPSCR until software clears them, and a
/// result does not clear any.
///
/// DDI 0403E.e A2.5.3.
#[test]
fn the_cumulative_flags_stay_set() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        ".fpu fpv4-sp-d16\n vdiv.f32 s3, s1, s0\n vsqrt.f32 s4, s2\n vadd.f32 s5, s1, s1"
    ));
    let m = run(&program, with([0.0, 1.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0));
    assert_eq!(m.cpu.s[3..6], [f(f32::INFINITY), 0x7FC0_0000, f(2.0)]);
    assert_eq!(m.cpu.fpscr, DZC | IOC);
}

/// FPSCR's controls select the rounding mode, flush-to-zero and default
/// NaN, and leave the other bits alone.
///
/// DDI 0403E.e A2.5.3 and A2.5.4.
#[test]
fn fpscr_selects_rounding_flush_to_zero_and_default_nan() {
    let program = code(thumb_asm!(cpu = "cortex-m4", ".fpu fpv4-sp-d16\n vdiv.f32 s3, s0, s1"));
    let third = |fpscr| run(&program, with([1.0, 3.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], fpscr));
    assert_eq!(third(0).cpu.s[3], 0x3EAA_AAAB);
    assert_eq!(third(RZ).cpu.s[3], 0x3EAA_AAAA);
    let m = third(RP | 0xF000_0000);
    assert_eq!((m.cpu.s[3], m.cpu.fpscr), (0x3EAA_AAAB, RP | 0xF000_0000 | IXC));

    let program = code(thumb_asm!(cpu = "cortex-m4", ".fpu fpv4-sp-d16\n vadd.f32 s3, s0, s1"));
    let setup = |fpscr| {
        move |m: &mut M4| {
            with([0.0; 8], fpscr)(m);
            m.cpu.s[0] = 1;
            m.cpu.s[1] = 0x7FC0_1234;
        }
    };
    let m = run(&program, setup(FZ));
    assert_eq!((m.cpu.s[3], m.cpu.fpscr), (0x7FC0_1234, FZ | IDC));
    let m = run(&program, setup(DN));
    assert_eq!((m.cpu.s[3], m.cpu.fpscr), (0x7FC0_0000, DN));
}

/// The first floating-point instruction of a context takes FPSCR's
/// controls from FPDSCR before it runs, with FPCCR.ASPEN set, as it is from
/// reset.
///
/// DDI 0403E.e B1.6.3, ExecuteFPCheck().
#[test]
fn a_new_fp_context_computes_with_fpdscr_s_controls() {
    let program = code(thumb_asm!(cpu = "cortex-m4", ".fpu fpv4-sp-d16\n vdiv.f32 s3, s0, s1"));
    let setup = |m: &mut M4| {
        enable_fpu(m);
        m.cpu.scs.write(FPDSCR - scs::BASE, Size::Word, RZ, 0, 0).unwrap();
        m.cpu.s[0] = f(1.0);
        m.cpu.s[1] = f(3.0);
        m.cpu.fpscr = DN;
    };
    let m = run(&program, setup);
    assert_eq!((m.cpu.s[3], m.cpu.fpscr), (0x3EAA_AAAA, RZ | IXC));
}

/// VABS, VNEG and VMOV only move the bits, changing the sign for VABS and
/// VNEG. They raise nothing for a NaN or a denormal, even in flush-to-zero
/// mode, and keep a NaN's payload in Default NaN mode.
///
/// 100166 0001-04 sections 7.2.2 and 7.2.6, table 7-3. DDI 0403E.e
/// A7.7.224, A7.7.240 and A7.7.249.
#[test]
fn vabs_vneg_and_vmov_only_move_bits() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            vabs.f32 s4, s0
            vneg.f32 s5, s0
            vmov.f32 s6, s0
            vabs.f32 s7, s1
            vneg.f32 s8, s1
        "
    ));
    let setup = |m: &mut M4| {
        with([0.0; 8], FZ | DN)(m);
        m.cpu.s[0] = 0xFF80_0001; // a signalling NaN
        m.cpu.s[1] = 0x0000_0001; // a denormal
    };
    let m = run(&program, setup);
    assert_eq!(m.cpu.s[4..9], [0x7F80_0001, 0x7F80_0001, 0xFF80_0001, 1, 0x8000_0001]);
    assert_eq!(m.cpu.fpscr, FZ | DN);
}

/// VMOV (immediate) writes the constant of table A6-6.
///
/// DDI 0403E.e A6.4.1 and A7.7.239.
#[test]
fn vmov_writes_an_immediate_constant() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        ".fpu fpv4-sp-d16\n vmov.f32 s0, #1.0\n vmov.f32 s31, #-0.125\n vmov.f32 s2, #31.0"
    ));
    let m = run(&program, enable_fpu);
    assert_eq!([m.cpu.s[0], m.cpu.s[31], m.cpu.s[2]], [f(1.0), f(-0.125), f(31.0)]);
}

/// VCMP writes FPSCR's flags as table A2-4 gives, which VMRS moves to
/// APSR. VCMPE raises Invalid Operation for a quiet NaN, which VCMP does
/// not.
///
/// DDI 0403E.e A7.7.226 and table A2-4.
#[test]
fn vcmp_writes_fpscr_s_flags() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        ".fpu fpv4-sp-d16\n vcmp.f32 s0, s1\n vmrs APSR_nzcv, fpscr"
    ));
    for (a, b, flags) in [
        (1.0, 1.0, 0x6000_0000),
        (-1.0, 0.0, 0x8000_0000),
        (2.0, 1.0, 0x2000_0000),
        (f32::NAN, 1.0, 0x3000_0000),
    ] {
        let m = run(&program, with([a, b, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0x9000_0000));
        assert_eq!((m.cpu.fpscr, m.cpu.apsr >> 28), (flags, flags >> 28), "{a} {b}");
    }
    let program = code(thumb_asm!(cpu = "cortex-m4", ".fpu fpv4-sp-d16\n vcmpe.f32 s0, #0.0"));
    let m = run(&program, with([f32::NAN, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0));
    assert_eq!(m.cpu.fpscr, 0x3000_0000 | IOC);
    let m = run(&program, with([-0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0));
    assert_eq!(m.cpu.fpscr, 0x6000_0000);
}

/// VCVT converts to a 32-bit integer rounding towards zero, and VCVTR as
/// FPSCR selects. From an integer, it rounds as FPSCR selects.
///
/// DDI 0403E.e A7.7.228.
#[test]
fn vcvt_converts_between_floating_point_and_integers() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            vcvt.s32.f32 s4, s0
            vcvtr.s32.f32 s5, s0
            vcvt.u32.f32 s6, s1
            vcvt.f32.s32 s7, s2
            vcvt.f32.u32 s8, s2
        "
    ));
    let setup = |m: &mut M4| {
        with([-2.75, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0)(m);
        m.cpu.s[2] = u32::MAX;
    };
    let m = run(&program, setup);
    assert_eq!(m.cpu.s[4..9], [-2i32 as u32, -3i32 as u32, 0, f(-1.0), f(4294967296.0)]);
    assert_eq!(m.cpu.fpscr, IOC | IXC);
}

/// VCVT between floating point and fixed point converts Sd in place, with
/// 16 or 32 bits and the fraction bits the encoding gives, and
/// sign-extends a signed 16-bit result.
///
/// DDI 0403E.e A7.7.229.
#[test]
fn vcvt_converts_between_floating_point_and_fixed_point() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            vcvt.s16.f32 s0, s0, #8
            vcvt.u16.f32 s1, s1, #4
            vcvt.s32.f32 s2, s2, #16
            vcvt.f32.s16 s3, s3, #8
            vcvt.f32.u32 s4, s4, #32
        "
    ));
    let setup = |m: &mut M4| {
        with([-1.5, 2.5, 3.25, 0.0, 0.0, 0.0, 0.0, 0.0], 0)(m);
        m.cpu.s[3] = 0x1234_FF80;
        m.cpu.s[4] = 0x8000_0000;
    };
    let m = run(&program, setup);
    assert_eq!(m.cpu.s[0..5], [0xFFFF_FE80, 0x0028, 0x0003_4000, f(-0.5), f(0.5)]);
    assert_eq!(m.cpu.fpscr, 0);
}

/// VCVTB and VCVTT convert between single precision and the bottom or top
/// half of a register in half precision, keeping the other half.
///
/// DDI 0403E.e A7.7.231.
#[test]
fn vcvtb_and_vcvtt_convert_a_half_of_a_register() {
    let program = code(thumb_asm!(
        cpu = "cortex-m4",
        "
            .fpu fpv4-sp-d16
            vcvtb.f32.f16 s4, s0
            vcvtt.f32.f16 s5, s0
            vcvtb.f16.f32 s1, s2
            vcvtt.f16.f32 s1, s3
        "
    ));
    let setup = |m: &mut M4| {
        enable_fpu(m);
        m.cpu.s[0] = 0xC000_3C00; // -2.0 on top, 1.0 below
        m.cpu.s[1] = 0x1111_1111;
        m.cpu.s[2] = f(0.5);
        m.cpu.s[3] = f(65536.0);
    };
    let m = run(&program, setup);
    assert_eq!(m.cpu.s[4..6], [f(1.0), f(-2.0)]);
    assert_eq!(m.cpu.s[1], 0x7C00_3800);
    // 65536 overflows half precision.
    assert_eq!(m.cpu.fpscr, 1 << 2 | IXC);
}

/// FPv4-SP has single precision only: a data-processing instruction with
/// sz set is UNDEFINED, and so are FPv5's VRINTR, VRINTZ, VRINTX and VCVT
/// between precisions, and the unallocated encodings of table A6-5.
///
/// DDI 0403E.e A6.4 table A6-5, and A7.7.224: "sz = 1 UNDEFINED in
/// single-precision only variants".
#[test]
fn data_processing_fpv4_sp_does_not_have_is_undefined() {
    for program in [
        // vadd.f64 d0, d1, d2
        [0xEE31, 0x0B02],
        // vrintr.f32 s0, s1 and vrintx.f32 s0, s1
        [0xEEB6, 0x0A60],
        [0xEEB7, 0x0A60],
        // vcvt.f64.f32 d0, s1
        [0xEEB7, 0x0AE0],
        // opc1 1x00 with opc3 x1, and opc2 1001 with opc3 x1
        [0xEE81, 0x0A42],
        [0xEEB9, 0x0A40],
    ] {
        assert_eq!(hard_fault(&program, enable_fpu), "an undefined instruction", "{program:04x?}");
    }
}

/// VMOV (immediate) with a (0) bit set, VCMP with #0.0 with one set, and
/// VCVT to fixed point with more fraction bits than its size are
/// UNPREDICTABLE.
///
/// DDI 0403E.e A7.7.226, A7.7.229 and A7.7.239.
#[test]
fn data_processing_with_a_wrong_bit_is_unpredictable() {
    for program in [
        // vmov.f32 s0, #1.0 with bit 7, then bit 5, set
        [0xEEB7, 0x0A80],
        [0xEEB7, 0x0A20],
        // vcmp.f32 s0, #0.0 with bit 0 set
        [0xEEB5, 0x0A41],
        // vcvt.s16.f32 s0, s0 with imm4:i 17
        [0xEEBE, 0x0A68],
    ] {
        let fault = fault(&program, enable_fpu);
        assert!(matches!(fault, ComponentFault::Unpredictable { .. }), "{program:04x?}: {fault:?}");
    }
}
