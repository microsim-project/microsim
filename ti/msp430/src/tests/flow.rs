//! Jumps, branches, calls and the stack. SLAU144K sections 3.4.3 and
//! 3.4.6.

use microsim_asm::msp430_asm;

use super::{byte, cycles, registers, run, word};

/// Each jump goes when its condition holds, and not otherwise: R5 gets a
/// bit for each jump that went. SLAU144K section 3.4.3, table 3-13.
#[test]
fn each_jump_tests_its_condition() {
    let r = registers(msp430_asm!(
        "
        clr r5
        mov #2, sr      ; Z
        jne 1f
        bis #0x0001, r5
    1:  jeq 1f
        jmp .
    1:  bis #0x0002, r5
        mov #1, sr      ; C
        jnc 1f
        bis #0x0004, r5
    1:  jc 1f
        jmp .
    1:  bis #0x0008, r5
        mov #4, sr      ; N
        jn 1f
        jmp .
    1:  bis #0x0010, r5
        jmp .
        "
    ));
    assert_eq!(r.r[5], 0x001F);
}

/// JGE goes when N .XOR. V is 0, and JL when it is 1: both see through an
/// overflow. SLAU144K sections 3.4.6.26 and 3.4.6.27.
#[test]
fn jge_and_jl_compare_signed_values_across_an_overflow() {
    let r = registers(msp430_asm!(
        "
        clr r5
        mov #0x7fff, r6
        cmp #-1, r6     ; 7FFFh - (-1) overflows: N=1, V=1
        jl 1f
        bis #0x0001, r5
    1:  jge 1f
        jmp .
    1:  mov #0x8000, r6
        cmp #1, r6      ; 8000h - 1 overflows: N=0, V=1
        jge 1f
        bis #0x0002, r5
    1:  jl 1f
        jmp .
    1:  jmp .
        "
    ));
    assert_eq!(r.r[5], 0x0003);
}

/// A jump takes 2 cycles whether it goes or not. SLAU144K section
/// 3.4.4.3: "regardless of whether the jump is taken or not".
#[test]
fn a_jump_takes_2_cycles_whether_it_goes_or_not() {
    let elf = msp430_asm!(
        "
        setz
        jeq 1f          ; goes
        nop
    1:  jne 2f          ; does not
    2:  jmp .
        "
    );
    assert_eq!(cycles(elf), [1, 2, 2]);
}

/// A jump's offset is a signed 10-bit count of words from the word after
/// it: "PCnew = PCold + 2 + PCoffset × 2". SLAU144K section 3.4.3.
#[test]
fn a_jump_goes_backwards_by_a_negative_offset() {
    let r = registers(msp430_asm!(
        "
        mov #3, r5
        clr r6
    1:  inc r6
        dec r5
        jnz 1b
        jmp .
        "
    ));
    assert_eq!((r.r[5], r.r[6]), (0, 3));
}

/// The longest jumps: +512 and -511 words. SLAU144K section 3.4.3: "-511
/// to +512 words relative to the PC value at the jump instruction".
#[test]
fn a_jump_reaches_512_words_ahead() {
    let r = registers(msp430_asm!(
        "
        jmp 1f          ; at 0C000h, to 0C400h
        .space 1018
        mov #0x55, r5   ; two words, skipped
    1:  mov #2, r6
        jmp .
        "
    ));
    assert_eq!((r.r[5], r.r[6]), (0, 2));
}

/// CALL pushes the address of the next instruction and RET pops it. SLAU144K
/// sections 3.4.6.9 and 3.4.6.36.
#[test]
fn call_and_ret_go_to_a_subroutine_and_back() {
    let m = run(msp430_asm!(
        "
        mov #0x0400, sp
        call #sub
        mov #2, r6
        jmp .
    sub:
        mov #1, r5
        ret
        "
    ));
    let r = m.cpu.registers();
    assert_eq!((r.r[5], r.r[6], r.sp()), (1, 2, 0x0400));
    assert_eq!(word(&m, 0x03FE), 0xC008, "the return address: after the CALL's two words");
}

/// CALL evaluates its operand before it pushes, so CALL @SP+ … takes the
/// address from the stack and then pushes its return: "dst is evaluated
/// and stored". SLAU144K section 3.4.6.9.
#[test]
fn call_takes_its_target_before_it_pushes() {
    let r = registers(msp430_asm!(
        "
        mov #0x0400, sp
        mov #0x0300, r5
        mov #sub, &0x0300
        call @r5+
        jmp .
    sub:
        mov r5, r6
        ret
        "
    ));
    assert_eq!((r.r[6], r.sp()), (0x0302, 0x0400));
}

/// BR is MOV dst,PC, from any source mode. SLAU144K section 3.4.6.8.
#[test]
fn br_goes_to_the_address_its_operand_gives() {
    let r = registers(msp430_asm!(
        "
        mov #1f, r5
        br r5
        mov #1, r6      ; skipped
    1:  mov #table, r7
        br @r7+
        mov #2, r6      ; skipped
    2:  br &table+2
        mov #3, r6      ; skipped
    3:  mov #4, r8
        mov #table+2, r9
        jmp .
    table:
        .word 2b, 3b
        "
    ));
    assert_eq!((r.r[6], r.r[7], r.r[8]), (0, r.r[9], 4));
}

/// PUSH decrements SP by 2, then writes; POP reads, then increments it by 2.
/// SLAU144K sections 3.4.6.34 and 3.4.6.35.
#[test]
fn push_and_pop_move_words_through_the_stack() {
    let m = run(msp430_asm!(
        "
        mov #0x0400, sp
        push #0x1234
        push #0x5678
        pop r5
        pop r6
        jmp .
        "
    ));
    let r = m.cpu.registers();
    assert_eq!((r.r[5], r.r[6], r.sp()), (0x5678, 0x1234, 0x0400));
    assert_eq!(word(&m, 0x03FC), 0x5678);
}

/// PUSH.B writes a byte at SP, which still goes down by 2: "The System
/// stack pointer (SP) is always decremented by two, independent of the byte
/// suffix". SLAU144K section 3.4.6.35.
#[test]
fn push_b_writes_one_byte_and_moves_sp_by_2() {
    let m = run(msp430_asm!(
        "
        mov #0x0400, sp
        mov #0xaaaa, &0x03fe
        push.b #0x55
        jmp .
        "
    ));
    assert_eq!(m.cpu.registers().sp(), 0x03FE);
    assert_eq!((byte(&m, 0x03FE), byte(&m, 0x03FF)), (0x55, 0xAA));
}

/// PUSH SR and POP SR save and restore the status register. SLAU144K
/// sections 3.4.6.34 and 3.4.6.35.
#[test]
fn push_sr_and_pop_sr_save_the_status_bits() {
    let r = registers(msp430_asm!(
        "
        mov #0x0400, sp
        mov #0x0105, sr
        push sr
        clr sr
        pop sr
        jmp .
        "
    ));
    assert_eq!(r.sr(), 0x0105);
}

/// POP.B to a register moves the low byte, and the "high byte of R7 is
/// 00h". SLAU144K section 3.4.6.34.
#[test]
fn pop_b_clears_the_high_byte_of_a_register() {
    let r = registers(msp430_asm!(
        "
        mov #0x0400, sp
        mov #0xffff, r7
        push #0x1234
        pop.b r7
        jmp .
        "
    ));
    assert_eq!((r.r[7], r.sp()), (0x0034, 0x0400));
}

/// NOP is MOV #0,R3, and changes nothing but the PC. SLAU144K section
/// 3.4.6.33.
#[test]
fn nop_changes_nothing_but_the_pc() {
    let before = registers(msp430_asm!("mov #0x0103, sr\n jmp ."));
    let after = registers(msp430_asm!("mov #0x0103, sr\n nop\n jmp ."));
    assert_eq!(after.r[1..], before.r[1..]);
    assert_eq!(after.pc(), before.pc() + 2);
}

/// An instruction may write to the PC from memory: ADD to the PC jumps
/// relative to the instruction after it, as the PC reads as the address of
/// the next word. SLAU144K section 3.2.1.
#[test]
fn add_to_the_pc_jumps_relative_to_the_next_instruction() {
    let r = registers(msp430_asm!(
        "
        add #4, pc
        mov #0x55, r5   ; two words, skipped
        mov #0x66, r6
        jmp .
        "
    ));
    assert_eq!((r.r[5], r.r[6]), (0, 0x66));
}
