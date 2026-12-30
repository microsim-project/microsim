//! Tests of the coprocessor against the PY32F031 Reference Manual V0.6 ("RM"),
//! on [`crate::testing`]'s bench.

use std::f64::consts::PI;

use microsim_asm::thumb_asm;
use microsim_core::FindingKind;
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::py32f031::{Config, Standalone, device};
use crate::testing::{Bench, RCC_AHBENR};

const BASE: u32 = 0x4002_3400;
const RCC_AHBRSTR: u32 = 0x4002_1028;
/// CORDICEN in RCC_AHBENR, and CORDICRST in RCC_AHBRSTR.
const CORDICEN: u32 = 1 << 25;
/// The interrupts of the square root and of the CORDIC.
const SQRT_IRQ: u32 = 30;
const IRQ: u32 = 31;

fn bench() -> Bench {
    let mut b = Bench::with(Config::new(device()), BASE).enable(RCC_AHBENR, CORDICEN);
    b.at(10);
    b
}

/// `value` in a register of q1.31.
fn q31(value: f64) -> u32 {
    ((value * f64::from(1_u32 << 31)) as i32).cast_unsigned()
}

fn from_q31(register: u32) -> f64 {
    f64::from(register.cast_signed()) / f64::from(1_u32 << 31)
}

#[track_caller]
fn assert_close(value: f64, expected: f64, within: f64) {
    assert!((value - expected).abs() <= within, "{value} is not {expected}");
}

/// RM section 31.3.2.1: an angle is given by π.
#[test]
fn the_sine_and_the_cosine_are_those_of_an_angle_by_pi() {
    for degrees in (-180..180).step_by(15) {
        let angle = f64::from(degrees) / 180.0;
        let mut b = bench();
        b.set(reg::CR, CORDIC_MODE | 24).set(reg::THETA, q31(angle)).at(34);
        let (sine, cosine) = (angle * PI).sin_cos();
        assert_close(from_q31(b.read(reg::SIN)), sine, 2.5e-6);
        assert_close(from_q31(b.read(reg::COS)), cosine, 2.5e-6);
    }
}

/// The values of Puya's example CORDIC_CalculateArctanMod_IT, which prints an
/// arctangent of 0.785 and a modulus of 0.353 after it takes out the gain of
/// RM section 31.3.2.3.
#[test]
fn the_modulus_has_the_gain_of_the_iterations() {
    let mut b = bench();
    let side = q31(0.25 / PI);
    b.set(reg::CR, 24).set(reg::X, side).set(reg::Y, side).at(34);
    assert_close(from_q31(b.read(reg::ARCTAN)) * PI, PI / 4.0, 1e-5);
    let modulus = from_q31(b.read(reg::MOD)) * PI;
    assert_close(modulus, 1.646_760_258 * 0.25 * 2_f64.sqrt(), 1e-5);
    assert_close(modulus * 0.607_252_935, 0.353_55, 1e-4);
}

/// RM section 31.3.2.1: the range of the arctangent is from -π/2 to π/2.
#[test]
fn the_arctangent_is_negative_below_the_x_axis() {
    let mut b = bench();
    b.set(reg::CR, 24).set(reg::X, q31(0.1)).set(reg::Y, q31(-0.4)).at(34);
    assert_close(from_q31(b.read(reg::ARCTAN)) * PI, (-4_f64).atan(), 1e-5);
}

/// RM section 31.2: "The number of clocks required for CORDIC calculation is
/// the same as that number of iterations". Section 31.4.11: BSY and ccff.
#[test]
fn a_calculation_takes_a_cycle_for_each_iteration() {
    for iterations in [1, 7, 24] {
        let mut b = bench();
        let end = 10 + u64::from(iterations);
        b.set(reg::CR, CORDIC_MODE | iterations).set(reg::THETA, q31(0.1));
        assert_eq!(b.at(end - 1).read(reg::SR), BSY);
        assert_eq!(b.at(end).read(reg::SR), CCFF);
        b.set(reg::SR, !CCFF);
        assert_eq!(b.read(reg::SR), 0);
    }
}

/// RM section 31.4.1: ARGSIZE and RESSIZE select q1.15. Section 31.4.3: "the
/// upper 16 bits as SIN [15: 0] sign bit".
#[test]
fn an_operand_and_a_result_can_have_16_bits() {
    let mut b = bench();
    // The upper half of the operand does not count.
    b.set(reg::CR, CORDIC_MODE | ARGSIZE | RESSIZE | 24).set(reg::THETA, 0x1234_C000).at(34);
    // The sine of -π/2 and the cosine, rounded down.
    assert_eq!(b.read(reg::SIN), 0xFFFF_8000);
    assert!(matches!(b.read(reg::COS), 0 | 0xFFFF_FFFF));
    let mut b = bench();
    b.set(reg::CR, CORDIC_MODE | ARGSIZE | 24).set(reg::THETA, 0x1555).at(34);
    assert_close(from_q31(b.read(reg::SIN)), 0.5, 4e-5);
}

/// RM section 31.4.1: VECSIZE has the operands and the results of the
/// arctangent have 24 bits, whatever RESSIZE and ARGSIZE are.
#[test]
fn an_arctangent_can_have_24_bits() {
    let mut b = bench();
    b.set(reg::CR, VECSIZE | ARGSIZE | RESSIZE | 24);
    b.set(reg::X, 0x20_0000).set(reg::Y, (-0x20_0000_i32).cast_unsigned()).at(34);
    let arctangent = b.read(reg::ARCTAN).cast_signed();
    assert!((arctangent + 0x20_0000).abs() <= 5, "{arctangent:#x}");
    let mut b = bench();
    b.set(reg::CR, VECSIZE | 24).set(reg::X, 1);
    assert!(b.refused(reg::Y, 0x0080_0000).contains("VECSIZE"));
}

/// RM section 31.3.2.4: "overflow occurs when the radius exceeds 0.6072 times
/// of the longest radius", and "the arctan result after overflow is 0".
/// Section 31.4.11: acef.
#[test]
fn a_vector_that_is_too_long_overflows() {
    for (radius, overflows) in [(0.6071, false), (0.6074, true)] {
        for angle in [-1.2_f64, 0.3, 1.0] {
            let mut b = bench();
            let (sine, cosine) = angle.sin_cos();
            b.set(reg::CR, 24).set(reg::X, q31(radius * cosine)).set(reg::Y, q31(radius * sine));
            assert_eq!(b.at(33).read(reg::SR), BSY);
            let flags = b.at(34).read(reg::SR);
            assert_eq!(flags, if overflows { CCFF | ACEF } else { CCFF }, "{radius}, {angle}");
            if overflows {
                assert_eq!(b.read(reg::ARCTAN), 0);
                b.mcu.sim.allow(FindingKind::UndefinedRegister);
                assert_eq!(b.read(reg::MOD), 0);
                assert_eq!(b.mcu.sim.findings()[0].kind, FindingKind::UndefinedRegister);
            }
        }
    }
}

/// RM section 31.4.1: with START_MODE set, START starts a calculation "when 1
/// is written and the BSY bit is 0", and "after the calculation is completed,
/// the hardware automatically clears" it.
#[test]
fn start_starts_a_calculation_and_clears_at_its_end() {
    let mut b = bench();
    let cr = START_MODE | CORDIC_MODE | 24;
    b.set(reg::CR, cr).set(reg::THETA, q31(0.5)).at(50);
    assert_eq!(b.read(reg::SR), 0);
    b.set(reg::CR, cr | START).at(60);
    assert_eq!(b.read(reg::CR), cr | START);
    // It is busy, so this does not start another.
    b.set(reg::CR, cr | START).at(74);
    assert_eq!((b.read(reg::CR), b.read(reg::SR)), (cr, CCFF));
    assert!(bench().refused(reg::CR, START | 24).contains("START_MODE"));
}

/// RM section 31.4.11: ccef is set "when BSY is 1, when writing data to CORDIC_
/// THETA, CORDIC_X, and CORDIC_Y".
#[test]
fn an_operand_written_during_a_calculation_is_an_error() {
    let mut b = bench();
    b.mcu.sim.allow(FindingKind::Busy);
    b.set(reg::CR, CORDIC_MODE | 24).set(reg::THETA, q31(0.5)).at(20);
    b.set(reg::THETA, q31(0.25));
    assert_eq!(b.read(reg::SR), BSY | CCEF);
    assert_eq!(b.mcu.sim.findings().len(), 1);
    b.at(34);
    assert_eq!(b.read(reg::SR), CCFF | CCEF);
    assert_close(from_q31(b.read(reg::SIN)), 1.0, 2.5e-6);
    assert!(b.unreadable(reg::THETA).contains("while BSY was set"));
    b.set(reg::SR, 0).set(reg::THETA, q31(0.0)).at(58);
    assert_eq!(b.read(reg::SR), CCFF);
}

/// RM section 31.4.11: "Writing 1 to this bit is invalid", and 0 clears it.
#[test]
fn a_flag_stays_when_1_is_written() {
    let mut b = bench();
    b.set(reg::CR, CORDIC_MODE | 24).set(reg::THETA, 0).set(reg::RAD, 4).at(40);
    assert_eq!(b.set(reg::SR, 0xF).read(reg::SR), CCFF | SCFF);
    assert_eq!(b.set(reg::SR, !SCFF).read(reg::SR), CCFF);
}

/// RM section 31.4.1: CORDIC_INT, SQRT_INT and the masks, of which 1 masks.
#[test]
fn a_flag_interrupts_when_enabled_and_not_masked() {
    let requests = |b: &Bench| [b.requests(IRQ), b.requests(SQRT_IRQ)];
    for (bits, cordic, root) in [
        (0, false, false),
        (CORDIC_INT, true, false),
        (SQRT_INT, false, true),
        (CORDIC_INT | CORDIC_INT_MASK, false, false),
        (SQRT_INT | SQRT_INT_MASK, false, false),
        (CORDIC_INT | CORDIC_ERROR_INT_MASK | ARCTAN_MOD_OV_MASK | SQRT_INT_MASK, true, false),
    ] {
        let mut b = bench();
        b.set(reg::CR, CORDIC_MODE | 24 | bits).set(reg::THETA, 0).set(reg::RAD, 4);
        assert_eq!(requests(b.at(25)), [false, false]);
        assert_eq!(requests(b.at(26)), [false, root]);
        assert_eq!(requests(b.at(33)), [false, root]);
        assert_eq!(requests(b.at(34)), [cordic, root]);
        b.set(reg::SR, 0).at(36);
        assert_eq!(requests(&b), [false, false]);
    }
}

/// RM section 31.4.1: the masks of the overflow and the input data error.
#[test]
fn an_error_interrupts_unless_masked() {
    for (mask, flag) in [(CORDIC_ERROR_INT_MASK, CCEF), (ARCTAN_MOD_OV_MASK, ACEF)] {
        for (masks, requested) in [(CORDIC_INT_MASK, true), (CORDIC_INT_MASK | mask, false)] {
            let mut b = bench();
            b.mcu.sim.allow(FindingKind::Busy);
            let long = if flag == ACEF { 0.7 } else { 0.1 };
            b.set(reg::CR, 24 | CORDIC_INT | masks).set(reg::X, q31(long)).set(reg::Y, 0).at(15);
            if flag == CCEF {
                b.set(reg::X, 0);
            }
            b.at(40);
            assert_eq!(b.read(reg::SR), CCFF | flag);
            assert_eq!(b.requests(IRQ), requested, "{masks:#x}");
        }
    }
}

/// RM section 31.2: "SQRT calculations require 16 clocks", on "a 32-bit
/// unsigned integer, and the square root is a 16-bit unsigned integer". Section
/// 31.4.10: the upper half is "symbol extension when read out".
#[test]
fn a_square_root_takes_16_cycles_and_is_rounded_down() {
    for (radicand, root) in [
        (0, 0),
        (1, 1),
        (15, 3),
        (16, 4),
        (0x3FFF_0000, 0x7FFE),
        (0x3FFF_0001, 0x7FFF),
        (u32::MAX, 0xFFFF_FFFF),
    ] {
        let mut b = bench();
        b.set(reg::RAD, radicand).at(25);
        assert_eq!(b.read(reg::SR), 0);
        assert!(b.unreadable(reg::SQRT).contains("before the square root"));
        assert!(b.refused(reg::RAD, 1).contains("while the square root"));
        b.at(26);
        assert_eq!((b.read(reg::SR), b.read(reg::RAD)), (SCFF, radicand));
        assert_eq!(b.read(reg::SQRT), root, "{radicand}");
    }
}

#[test]
fn what_the_manual_does_not_describe_is_refused() {
    let mut b = bench();
    b.set(reg::X, q31(0.1));
    assert!(b.unreadable(reg::SR).contains("one of CORDIC_X and CORDIC_Y"));
    assert!(b.refused(reg::CR, CORDIC_MODE | 24).contains("one of CORDIC_X and CORDIC_Y"));
    for x in [0, q31(-0.1)] {
        let mut b = bench();
        b.set(reg::X, x);
        assert!(b.refused(reg::Y, q31(0.1)).contains("not positive"));
    }
    assert!(bench().refused(reg::THETA, 0).contains("CORDIC_MODE does not select"));
    for iterations in [0, 25, 31] {
        let mut b = bench();
        b.set(reg::CR, CORDIC_MODE | iterations);
        assert!(b.refused(reg::THETA, 0).contains("ITERATION"));
    }
    for (offset, value, what) in [
        (reg::CR, 1 << 10, "reserved bit"),
        (reg::SIN, 0, "read-only"),
        (reg::COS, 0, "read-only"),
        (reg::MOD, 0, "read-only"),
        (reg::ARCTAN, 0, "read-only"),
        (reg::SQRT, 0, "read-only"),
    ] {
        assert!(bench().refused(offset, value).contains(what), "{offset:#x}");
    }
    let mut b = bench();
    b.set(reg::CR, CORDIC_MODE | 24).set(reg::THETA, 0).at(20);
    assert!(b.unreadable(reg::SIN).contains("while BSY is set"));
    assert!(b.refused(reg::CR, 24).contains("while BSY is set"));
    b.at(34);
    assert!(b.unreadable(reg::MOD).contains("other function"));
    b.set(reg::CR, CORDIC_MODE | RESSIZE | 24);
    assert!(b.unreadable(reg::SIN).contains("another width"));
    let mut b = Bench::with(Config::new(device()), BASE);
    assert!(b.unreadable(reg::SR).contains("clock disabled"));
}

#[test]
fn the_clock_cannot_stop_during_a_calculation() {
    let mut b = bench();
    b.set(reg::RAD, 4);
    let clocked = b.mcu.read(RCC_AHBENR, Size::Word).unwrap() & !CORDICEN;
    let fault = b.mcu.write(RCC_AHBENR, Size::Word, clocked).unwrap_err().to_string();
    assert!(fault.contains("a peripheral that is running"), "{fault}");
    b.at(30).mcu.write(RCC_AHBENR, Size::Word, clocked).unwrap();
}

/// RM section 8.6.9: CORDICRST.
#[test]
fn a_reset_by_rcc_resets_the_coprocessor() {
    let mut b = bench();
    b.set(reg::CR, CORDIC_MODE | 20).set(reg::RAD, 9).set(reg::THETA, 5).at(20);
    b.mcu.write(RCC_AHBRSTR, Size::Word, CORDICEN).unwrap();
    b.mcu.write(RCC_AHBRSTR, Size::Word, 0).unwrap();
    b.at(60);
    for register in REGISTERS {
        assert_eq!(Some(b.read(register.offset)), register.reset, "{}", register.name);
    }
}

/// Table 6-2 of the RM has the clocks stop in Stop mode, and no word on a
/// calculation.
#[test]
fn stop_mode_during_a_calculation_is_refused() {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            ldr r0, =0x40021038   @ RCC_AHBENR
            ldr r1, [r0]
            movs r2, #1
            lsls r2, r2, #25      @ CORDICEN
            orrs r1, r2
            str r1, [r0]
            ldr r0, =0xE000ED10   @ SCR
            movs r1, #4           @ SLEEPDEEP
            str r1, [r0]
            ldr r0, =0x40023420   @ DSP_RAD
            str r1, [r0]
            wfi
            b .
            .ltorg
        "
    );
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    let error = mcu.advance_to(Time::from_ms(1)).unwrap_err().to_string();
    assert!(error.contains("Stop mode while the CORDIC"), "{error}");
}
