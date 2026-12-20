//! ADD, ADDC, SUB, SUBC, CMP and DADD, and the status bits they set.
//! SLAU144K section 3.4.6.

use microsim_asm::msp430_asm;

use super::{fault, registers, run, word};
use crate::flag::{C, N, V, Z};
use microsim_core::ComponentFault;

/// The status bits V, N, Z and C after the program.
fn status(elf: &[u8]) -> u16 {
    registers(elf).sr() & (V | N | Z | C)
}

/// "src + dst → dst". SLAU144K section 3.4.6.2.
#[test]
fn add_adds_the_source_to_the_destination() {
    let r = registers(msp430_asm!("mov #0x1234, r5\n add #0x1111, r5\n jmp ."));
    assert_eq!(r.r[5], 0x2345);
}

/// C is the carry from the result, and Z is set for a zero result. SLAU144K
/// section 3.4.6.2.
#[test]
fn add_sets_carry_and_zero_when_it_wraps() {
    assert_eq!(status(msp430_asm!("mov #0xffff, r5\n add #1, r5\n jmp .")), C | Z);
}

/// V is set on an arithmetic overflow: two positive operands with a negative
/// result. SLAU144K section 3.4.6.2 and table 3-1.
#[test]
fn add_sets_overflow_when_positives_give_a_negative() {
    assert_eq!(status(msp430_asm!("mov #0x7fff, r5\n add #1, r5\n jmp .")), V | N);
}

/// Two negative operands with a positive result overflow too, and carry.
/// SLAU144K table 3-1.
#[test]
fn add_sets_overflow_when_negatives_give_a_positive() {
    assert_eq!(status(msp430_asm!("mov #0x8000, r5\n add #0x8000, r5\n jmp .")), V | Z | C);
}

/// ADD.B adds the low bytes, and C is the carry from bit 7: "Carry
/// occurred, if (R5) ≥ 246". SLAU144K section 3.4.6.2.
#[test]
fn add_b_carries_from_the_low_byte() {
    let m = run(msp430_asm!("mov #0x12f6, r5\n add.b #10, r5\n mov sr, r6\n jmp ."));
    let r = m.cpu.registers();
    assert_eq!((r.r[5], r.r[6] & (C | Z)), (0x0000, C | Z));
}

/// "src + dst + C → dst", which carries a sum across words: the example of
/// SLAU144K section 3.4.6.3, adding the 32-bit counter at R13 to the one
/// eleven words above it.
#[test]
fn addc_carries_a_sum_across_words() {
    let m = run(msp430_asm!(
        "
        mov #0x0300, r13
        mov #0xffff, &0x0300
        mov #0x0001, &0x0302
        mov #0x0001, &0x0316
        mov #0x0002, &0x0318
        add @r13+, 20(r13)
        addc @r13+, 20(r13)
        jmp .
        "
    ));
    assert_eq!((word(&m, 0x0316), word(&m, 0x0318)), (0x0000, 0x0004));
    assert_eq!(m.cpu.registers().r[13], 0x0304);
}

/// "dst + .NOT.src + 1 → dst". SLAU144K section 3.4.6.46.
#[test]
fn sub_subtracts_the_source_from_the_destination() {
    let r = registers(msp430_asm!("mov #0x5000, r5\n sub #0x1234, r5\n jmp ."));
    assert_eq!(r.r[5], 0x3DCC);
}

/// C is set when nothing is borrowed, and reset on a borrow: it is the
/// carry of dst + .NOT.src + 1. SLAU144K section 3.4.6.46.
#[test]
fn sub_resets_carry_on_a_borrow() {
    assert_eq!(status(msp430_asm!("mov #5, r5\n sub #5, r5\n jmp .")), Z | C);
    assert_eq!(status(msp430_asm!("mov #5, r5\n sub #6, r5\n jmp .")), N);
}

/// Subtracting a negative from a positive can overflow. SLAU144K section
/// 3.4.6.46 and table 3-1.
#[test]
fn sub_sets_overflow_when_the_difference_does_not_fit() {
    assert_eq!(status(msp430_asm!("mov #0x7fff, r5\n sub #-2, r5\n jmp .")), V | N);
}

/// "dst + .NOT.src + C → dst": with C reset, one more is taken away.
/// SLAU144K section 3.4.6.47.
#[test]
fn subc_takes_away_one_more_without_carry() {
    let r = registers(msp430_asm!(
        "
        mov #10, r5
        clrc
        subc #3, r5
        mov #10, r6
        setc
        subc #3, r6
        jmp .
        "
    ));
    assert_eq!((r.r[5], r.r[6]), (6, 7));
}

/// CMP sets the status bits of dst - src and leaves both operands as they
/// are. SLAU144K section 3.4.6.14.
#[test]
fn cmp_sets_the_status_bits_without_storing() {
    let r = registers(msp430_asm!(
        "
        mov #3, r5
        mov #7, r6
        cmp r6, r5
        mov sr, r7
        jmp .
        "
    ));
    assert_eq!((r.r[5], r.r[6], r.r[7] & (V | N | Z | C)), (3, 7, N));
}

/// CMP.B compares the low bytes only. SLAU144K section 3.4.6.14.
#[test]
fn cmp_b_compares_the_low_bytes() {
    assert_eq!(status(msp430_asm!("mov #0x1234, r5\n cmp.b #0x34, r5\n jmp .")), Z | C);
}

/// DADD adds four BCD digits and the carry. C is set if "the result is
/// greater than 9999". SLAU144K section 3.4.6.16.
#[test]
fn dadd_adds_decimally() {
    let m = run(msp430_asm!(
        "
        mov #0x1999, r5
        clrc
        dadd #0x8001, r5
        jc 1f
        mov #0, r6
        jmp .
    1:  mov #1, r6
        jmp .
        "
    ));
    let r = m.cpu.registers();
    assert_eq!((r.r[5], r.r[6]), (0x0000, 1));
}

/// "The two-digit decimal counter in the RAM byte CNT is incremented by
/// one", with SETC and DADD.B #0, which is DADC.B. SLAU144K sections
/// 3.4.6.15 and 3.4.6.16.
#[test]
fn dadc_b_counts_a_byte_up_decimally() {
    let m = run(msp430_asm!(
        "
        mov.b #0x39, &0x0301
        setc
        dadd.b #0, &0x0301
        jmp .
        "
    ));
    assert_eq!(m.mem.peek(0x0301), Some(0x40));
}

/// DADD leaves V undefined, SLAU144K section 3.4.6.16, so the core faults
/// when SR is read before V is set again.
#[test]
fn reading_sr_after_dadd_faults() {
    let fault = fault(msp430_asm!("clrc\n dadd #1, r5\n mov sr, r6\n jmp ."));
    assert!(matches!(fault, ComponentFault::Undefined { .. }), "{fault:?}");
}

/// SETC and CLRC after DADD change only C: the second DADD of SLAU144K
/// section 3.4.6.16's example "DADD.B #0,CNT ; equivalent to DADC.B CNT"
/// follows SETC.
#[test]
fn setc_and_clrc_work_after_dadd() {
    let r = registers(msp430_asm!(
        "
        clrc
        dadd #0x0009, r5
        setc
        dadd #0, r5
        clrc
        jmp .
        "
    ));
    assert_eq!(r.r[5], 0x0010);
}

/// BIS and BIC on SR keep V undefined after DADD, unless they set or clear
/// it: SR still faults when read after SETC.
#[test]
fn setc_keeps_v_undefined_after_dadd() {
    let fault = fault(msp430_asm!(
        "clrc
 dadd #1, r5
 setc
 mov sr, r6
 jmp ."
    ));
    assert!(matches!(fault, ComponentFault::Undefined { .. }), "{fault:?}");
}

/// Clearing V with BIC makes it defined.
#[test]
fn clearing_v_defines_it_after_dadd() {
    let r = registers(msp430_asm!(
        "clrc
 dadd #1, r5
 bic #0x0100, sr
 mov sr, r6
 jmp ."
    ));
    assert_eq!(r.r[6] & V, 0);
}

/// The core says when V is undefined.
#[test]
fn the_core_says_when_v_is_undefined() {
    let mut m = super::machine(msp430_asm!("clrc\n dadd #1, r5\n add #0, r5\n jmp ."));
    assert!(m.cpu.v_defined());
    m.step().unwrap();
    m.step().unwrap();
    assert!(!m.cpu.v_defined(), "after DADD");
    m.step().unwrap();
    assert!(m.cpu.v_defined(), "after ADD");
}

/// Setting V again, as with ADD, makes it defined.
#[test]
fn an_instruction_that_sets_v_defines_it_after_dadd() {
    let r = registers(msp430_asm!("clrc\n dadd #1, r5\n add #0, r5\n mov sr, r6\n jmp ."));
    assert_eq!(r.r[6] & V, 0);
}

/// "The result is not defined for non-BCD numbers". SLAU144K section
/// 3.4.6.16.
#[test]
fn dadd_of_a_digit_above_9_faults() {
    let fault = fault(msp430_asm!("mov #0x000a, r5\n dadd #1, r5\n jmp ."));
    assert!(matches!(fault, ComponentFault::Undefined { .. }), "{fault:?}");
}

/// INC is ADD #1, DEC is SUB #1, and TST is CMP #0, which "always" sets C
/// and resets V. SLAU144K sections 3.4.6.17, 3.4.6.21 and 3.4.6.50.
#[test]
fn the_emulated_arithmetic_instructions_work() {
    let r = registers(msp430_asm!(
        "
        mov #0x00ff, r5
        inc r5
        mov #0, r6
        dec r6
        incd r7
        decd r8
        tst r6
        mov sr, r9
        jmp .
        "
    ));
    assert_eq!((r.r[5], r.r[6], r.r[7], r.r[8]), (0x0100, 0xFFFF, 2, 0xFFFE));
    assert_eq!(r.r[9] & (V | N | Z | C), N | C);
}

/// ADC adds the carry and SBC subtracts its inverse. SLAU144K sections
/// 3.4.6.1 and 3.4.6.42.
#[test]
fn adc_and_sbc_use_the_carry() {
    let r = registers(msp430_asm!(
        "
        mov #5, r5
        setc
        adc r5
        mov #5, r6
        clrc
        sbc r6
        jmp .
        "
    ));
    assert_eq!((r.r[5], r.r[6]), (6, 4));
}
