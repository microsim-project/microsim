//! Unit tests of the floating-point extension's data processing: that the
//! instructions of FPv4-SP run on this core too, and that each one FPv5 adds
//! does its operation on the registers its encoding names. The arithmetic
//! itself has its own tests in `softfloat`.
//!
//! Sections are those of DDI 0553B.z.

use super::*;

const FPCCR: u32 = 0xE000_EF34;

const IOC: u32 = 1 << 0;
const IXC: u32 = 1 << 4;
const RP: u32 = 1 << 22;
const RM: u32 = 2 << 22;

/// The bits of `x`.
fn f(x: f32) -> u32 {
    x.to_bits()
}

/// The FPU with its first registers set to `s` and FPSCR to `fpscr`.
/// FPCCR.ASPEN is clear, so that the first instruction keeps FPSCR.
fn with(s: &[f32], fpscr: u32) -> impl FnOnce(&mut M33) {
    move |m: &mut M33| {
        m.cpu.scs.write(FPCCR - scs::BASE, Size::Word, 0, 0, 0).unwrap();
        fpu_permit(m);
        for (i, x) in s.iter().enumerate() {
            m.cpu.s[i] = f(*x);
        }
        m.cpu.fpscr = fpscr;
    }
}

/// Section C2.3.1.1.3: the instructions that FPv4-SP has too.
///
/// 100230 0004-00 gives no cycles. These are the Cortex-M4's, from 100166
/// 0001-04 table 7-1.
#[test]
fn the_arithmetic_of_fpv4_runs_with_the_cycles_of_the_cortex_m4() {
    let program = code(thumb_asm!(
        cpu = "cortex-m33",
        "
            .fpu fpv5-sp-d16
            vadd.f32 s4, s0, s1
            vmul.f32 s5, s0, s1
            vfma.f32 s2, s0, s1
            vdiv.f32 s6, s0, s1
            vsqrt.f32 s7, s1
            vcvt.s32.f32 s8, s0
            vcmp.f32 s0, s1
        "
    ));
    let mut m = machine(&program);
    with(&[3.0, 4.0, 1.0], 0)(&mut m);
    let cycles: Vec<u32> = (0..7).map(|_| m.step().unwrap()).collect();
    assert_eq!(cycles, [1, 1, 3, 14, 14, 1, 1]);
    assert_eq!(m.cpu.s[2], f(13.0));
    assert_eq!(m.cpu.s[4..9], [f(7.0), f(12.0), f(0.75), f(2.0), 3]);
    assert_eq!(m.cpu.fpscr, 0x8000_0000);
}

/// Section C2.4.471: VSEL takes `Sn` if the condition holds in APSR, and `Sm`
/// if not. It only moves the bits, so a signalling NaN raises nothing.
#[test]
fn vsel_selects_by_the_flags_of_apsr() {
    let program = code(thumb_asm!(
        cpu = "cortex-m33",
        "
            .fpu fpv5-sp-d16
            vseleq.f32 s4, s1, s2
            vselvs.f32 s5, s1, s2
            vselge.f32 s6, s1, s2
            vselgt.f32 s31, s1, s2
        "
    ));
    const N: u32 = 1 << 31;
    const Z: u32 = 1 << 30;
    const V: u32 = 1 << 28;
    // Whether EQ, VS, GE and GT hold.
    for (apsr, holds) in [
        (0, [false, false, true, true]),
        (Z, [true, false, true, false]),
        (N, [false, false, false, false]),
        (V, [false, true, false, false]),
        (N | V, [false, true, true, true]),
        (N | Z | V, [true, true, true, false]),
    ] {
        let m = run(&program, |m| {
            with(&[], 0)(m);
            (m.cpu.s[1], m.cpu.s[2]) = (0x7F80_0001, 7);
            m.cpu.apsr = apsr;
        });
        let selected = [m.cpu.s[4], m.cpu.s[5], m.cpu.s[6], m.cpu.s[31]];
        assert_eq!(selected, holds.map(|holds| if holds { 0x7F80_0001 } else { 7 }), "{apsr:08x}");
        assert_eq!((m.cpu.fpscr, m.cpu.apsr), (0, apsr));
    }
}

/// Sections C2.4.370 and C2.4.375.
#[test]
fn vmaxnm_and_vminnm_take_the_larger_and_the_smaller() {
    let program = code(thumb_asm!(
        cpu = "cortex-m33",
        "
            .fpu fpv5-sp-d16
            vmaxnm.f32 s4, s0, s1
            vminnm.f32 s5, s0, s1
            vmaxnm.f32 s31, s2, s1
        "
    ));
    let m = run(&program, with(&[-3.0, 2.0, f32::NAN], 0));
    assert_eq!([m.cpu.s[4], m.cpu.s[5], m.cpu.s[31]], [f(2.0), f(-3.0), f(2.0)]);
    assert_eq!(m.cpu.fpscr, 0);
}

/// Sections C2.4.456 to C2.4.462: VRINTA, VRINTN, VRINTP, VRINTM and VRINTZ
/// round as their names say, and VRINTR and VRINTX as FPSCR does. Only VRINTX
/// raises Inexact.
#[test]
fn vrint_rounds_to_an_integer_in_floating_point() {
    let program = code(thumb_asm!(
        cpu = "cortex-m33",
        "
            .fpu fpv5-sp-d16
            vrinta.f32.f32 s4, s1
            vrintn.f32.f32 s5, s1
            vrintp.f32.f32 s6, s1
            vrintm.f32.f32 s7, s1
            vrintz.f32.f32 s8, s1
            vrintr.f32.f32 s9, s1
        "
    ));
    for (x, a, n, p, m, z) in [(2.5, 3.0, 2.0, 3.0, 2.0, 2.0), (-2.5, -3.0, -2.0, -2.0, -3.0, -2.0)]
    {
        for (fpscr, r) in [(RP, p), (RM, m)] {
            let machine = run(&program, with(&[0.0, x], fpscr));
            assert_eq!(machine.cpu.s[4..10], [a, n, p, m, z, r].map(f), "{x}");
            assert_eq!(machine.cpu.fpscr, fpscr);
        }
    }
    let program = code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vrintx.f32.f32 s4, s1"));
    for (x, result, flags) in [(2.25, 3.0, IXC), (2.0, 2.0, 0)] {
        let m = run(&program, with(&[0.0, x], RP));
        assert_eq!((m.cpu.s[4], m.cpu.fpscr), (f(result), RP | flags));
    }
}

/// Sections C2.4.331 and C2.4.333 to C2.4.335: VCVTA, VCVTN, VCVTP and VCVTM
/// round as their names say, whatever FPSCR selects, to a signed or an
/// unsigned integer.
#[test]
fn vcvt_with_a_rounding_mode_converts_to_an_integer() {
    let program = code(thumb_asm!(
        cpu = "cortex-m33",
        "
            .fpu fpv5-sp-d16
            vcvta.s32.f32 s4, s1
            vcvtn.s32.f32 s5, s1
            vcvtp.s32.f32 s6, s1
            vcvtm.s32.f32 s7, s1
            vcvta.u32.f32 s8, s2
            vcvtn.u32.f32 s9, s2
            vcvtp.u32.f32 s10, s2
            vcvtm.u32.f32 s11, s2
        "
    ));
    let m = run(&program, with(&[0.0, -2.5, 2.5], RP));
    assert_eq!(m.cpu.s[4..8], [-3i32, -2, -2, -3].map(|x| x as u32));
    assert_eq!(m.cpu.s[8..12], [3, 2, 3, 2]);
    assert_eq!(m.cpu.fpscr, RP | IXC);
    // 3000000000 fits only an unsigned integer, and -2.5 only a signed one.
    let program = code(thumb_asm!(
        cpu = "cortex-m33",
        ".fpu fpv5-sp-d16\n vcvta.u32.f32 s4, s1\n vcvta.s32.f32 s5, s1\n vcvta.u32.f32 s6, s2"
    ));
    let m = run(&program, with(&[0.0, 3e9, -2.5], 0));
    assert_eq!(m.cpu.s[4..7], [3_000_000_000, 0x7FFF_FFFF, 0]);
    assert_eq!(m.cpu.fpscr, IOC);
}

/// 100230 0004-00 section C.7: in an IT block, where the architecture makes
/// them UNPREDICTABLE, the instructions without a condition behave "as a
/// regular conditional instruction according to the position of the instruction
/// in the IT block".
#[test]
fn the_instructions_without_a_condition_are_conditional_in_an_it_block() {
    // ITE EQ, then vmaxnm.f32 s4, s0, s1 and vrinta.f32 s5, s1.
    let program = [0xBF0C, 0xFE80, 0x2A20, 0xFEF8, 0x2A60];
    for (apsr, results) in [(1 << 30, [f(2.5), 0]), (0, [0, f(3.0)])] {
        let m = run(&program, |m| {
            with(&[1.0, 2.5], 0)(m);
            m.cpu.apsr = apsr;
        });
        assert_eq!([m.cpu.s[4], m.cpu.s[5]], results);
    }
}

/// Section E2.1.127, ExecuteFPCheck(): the instructions that FPv5 adds start
/// a floating-point context too, and take FPSCR from FPDSCR.
#[test]
fn an_instruction_of_fpv5_starts_a_context() {
    let program = code(thumb_asm!(cpu = "cortex-m33", ".fpu fpv5-sp-d16\n vrintr.f32.f32 s1, s0"));
    let m = run(&program, |m| {
        fpu_permit(m);
        m.cpu.scs.write(0xE000_EF3C - scs::BASE, Size::Word, RP, 0, 0).unwrap();
        m.cpu.s[0] = f(1.25);
    });
    assert_eq!((m.cpu.s[1], m.cpu.fpscr, m.cpu.control()), (f(2.0), RP, 4));
}

/// Section C2.3.1.1.3 has what each encoding is. "size == 11 UNDEFINED in
/// single-precision only implementations", and VMOVX and VINS are "Armv8.1-M
/// Floating-point Extension only".
#[test]
fn double_precision_and_what_armv8_1_adds_are_undefined() {
    for program in [
        // vadd.f64, vsel.f64, vmaxnm.f64, vrinta.f64, vrintr.f64 and
        // vcvta.s32.f64
        [0xEE31, 0x0B02],
        [0xFE01, 0x0B02],
        [0xFE81, 0x0B02],
        [0xFEB8, 0x0B41],
        [0xEEB6, 0x0B41],
        [0xFEBC, 0x0BC1],
        // vcvt.f64.f32 and vcvt.f32.f64
        [0xEEB7, 0x0AE0],
        [0xEEB7, 0x0BC0],
        // vmovx.f16 s0, s1 and vins.f16 s0, s1
        [0xFEB0, 0x0A60],
        [0xFEB0, 0x0AE0],
        // VSEL with bit 6 set, VRINTA with bit 7 set, or with bit 6 clear, and
        // opc1 1x01 and 1x10 without a condition
        [0xFE01, 0x0A42],
        [0xFEB8, 0x0AE0],
        [0xFEB8, 0x0A20],
        [0xFE91, 0x0A02],
        [0xFEA1, 0x0A02],
    ] {
        assert_eq!(hard_fault(&program, fpu_permit), "an undefined instruction", "{program:04x?}");
    }
}
