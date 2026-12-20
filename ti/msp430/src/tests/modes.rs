//! The addressing modes, the constant generators and byte operations on
//! registers. SLAU144K sections 3.2 and 3.3.

use microsim_asm::msp430_asm;

use super::{byte, registers, run, word};

/// Register mode: the content of R10 to R11, R10 unchanged. SLAU144K
/// section 3.3.1, table 3-4.
#[test]
fn register_mode_moves_between_registers() {
    let r = registers(msp430_asm!("mov #0xa023, r10\n mov #0xfa15, r11\n mov r10, r11\n jmp ."));
    assert_eq!((r.r[10], r.r[11]), (0xA023, 0xA023));
}

/// Indexed mode: the example of SLAU144K section 3.3.2, table 3-5, with
/// R5 = 0280h and R6 = 028Ch: 2(R5) is 0282h and 6(R6) 0292h.
#[test]
fn indexed_mode_adds_the_word_after_the_instruction() {
    let m = run(msp430_asm!(
        "
        mov #0x0280, r5
        mov #0x028c, r6
        mov #0x1234, &0x0282
        mov #0x5555, &0x0292
        mov 2(r5), 6(r6)
        jmp .
        "
    ));
    assert_eq!(word(&m, 0x0292), 0x1234);
    assert_eq!(m.cpu.registers().r[5], 0x0280);
}

/// An index is a 16-bit offset that wraps: -2(R5) is 2 below R5.
#[test]
fn a_negative_index_is_below_the_register() {
    let m = run(msp430_asm!("mov #0x0302, r5\n mov #0x7777, -2(r5)\n jmp ."));
    assert_eq!(word(&m, 0x0300), 0x7777);
}

/// Symbolic mode: the PC plus the word after the instruction, the PC being
/// the address of that word. SLAU144K section 3.3.3, table 3-6.
#[test]
fn symbolic_mode_is_relative_to_the_pc() {
    let r = registers(msp430_asm!(
        "
        mov data, r5
        jmp .
    data:
        .word 0xa123
        "
    ));
    assert_eq!(r.r[5], 0xA123);
}

/// Absolute mode: indexed with SR, whose base is 0. SLAU144K section 3.3.4,
/// table 3-7.
#[test]
fn absolute_mode_takes_the_address_as_it_is() {
    let m = run(msp430_asm!("mov #0xa123, &0x0300\n mov &0x0300, &0x0304\n jmp ."));
    assert_eq!(word(&m, 0x0304), 0xA123);
}

/// Indirect register mode: R10 points to the operand and stays as it is.
/// SLAU144K section 3.3.5, table 3-8.
#[test]
fn indirect_mode_reads_where_the_register_points() {
    let m = run(msp430_asm!(
        "
        mov #0x0300, r10
        mov #0x0311, r11
        mov.b #0x5b, &0x0300
        mov.b @r10, 0(r11)
        jmp .
        "
    ));
    assert_eq!(byte(&m, 0x0311), 0x5B);
    assert_eq!(m.cpu.registers().r[10], 0x0300);
}

/// Indirect autoincrement: R10 goes up by 2 after a word. SLAU144K section
/// 3.3.6, table 3-9.
#[test]
fn autoincrement_adds_2_after_a_word() {
    let m = run(msp430_asm!(
        "
        mov #0x0300, r10
        mov #0x5bc1, &0x0300
        mov @r10+, &0x0320
        jmp .
        "
    ));
    assert_eq!(word(&m, 0x0320), 0x5BC1);
    assert_eq!(m.cpu.registers().r[10], 0x0302);
}

/// "Rn is incremented afterwards by 1 for .B instructions". SLAU144K table
/// 3-3.
#[test]
fn autoincrement_adds_1_after_a_byte() {
    let r = registers(msp430_asm!("mov #0x0300, r10\n mov.b @r10+, r11\n jmp ."));
    assert_eq!(r.r[10], 0x0301);
}

/// SP goes up by 2 after a byte too: POP.B is MOV.B @SP+, and "SP + 2 →
/// SP". SLAU144K section 3.4.6.34.
#[test]
fn autoincrement_of_sp_adds_2_after_a_byte() {
    let r = registers(msp430_asm!("mov #0x0400, sp\n push #0x1234\n pop.b r5\n jmp ."));
    assert_eq!((r.r[5], r.sp()), (0x0034, 0x0400));
}

/// Immediate mode: @PC+, the word after the instruction. SLAU144K section
/// 3.3.7, table 3-10.
#[test]
fn immediate_mode_takes_the_word_after_the_instruction() {
    let m = run(msp430_asm!("mov #0x45, &0x0300\n jmp ."));
    assert_eq!(word(&m, 0x0300), 0x0045);
}

/// The six constants of R2 and R3, with As 10 and 11 for R2 and 00 to 11
/// for R3. SLAU144K section 3.2.4, table 3-2.
#[test]
fn the_constant_generators_give_six_constants() {
    let r = registers(msp430_asm!(
        "
        .word 0x4224 ; mov r2 as=10, r4: #4
        .word 0x4235 ; mov r2 as=11, r5: #8
        .word 0x4306 ; mov r3 as=00, r6: #0
        .word 0x4317 ; mov r3 as=01, r7: #1
        .word 0x4328 ; mov r3 as=10, r8: #2
        .word 0x4339 ; mov r3 as=11, r9: #-1
        jmp .
        "
    ));
    assert_eq!(r.r[4..10], [4, 8, 0, 1, 2, 0xFFFF]);
}

/// The constant generator's -1 is 0FFh in a byte operation.
#[test]
fn minus_one_is_0ffh_as_a_byte() {
    let r = registers(msp430_asm!("mov.b #-1, r5\n jmp ."));
    assert_eq!(r.r[5], 0x00FF);
}

/// R3 takes nothing: the constant generators "act as source-only
/// registers", and NOP is MOV R3,R3. SLAU144K sections 3.2.4 and
/// 3.4.6.33.
#[test]
fn writes_to_r3_are_lost() {
    let r = registers(msp430_asm!("mov #5, r3\n nop\n mov r3, r4\n jmp ."));
    assert_eq!((r.r[3], r.r[4]), (0, 0));
}

/// A byte instruction on a register uses its low byte and clears the high
/// byte of the result: the examples of SLAU144K section 3.2.5, figure 3-7.
#[test]
fn byte_operations_use_the_low_byte_of_a_register() {
    let m = run(msp430_asm!(
        "
        mov #0xa28f, r5
        mov #0x0303, r6
        mov.b #0x12, &0x0303
        add.b r5, 0(r6)
        mov #0x1202, r7
        mov #0x0323, r8
        mov.b #0x5f, &0x0323
        add.b @r8, r7
        jmp .
        "
    ));
    assert_eq!(byte(&m, 0x0303), 0xA1);
    assert_eq!(m.cpu.registers().r[7], 0x0061);
}

/// The PC as a source register is the address of the next word. SLAU144K
/// section 3.2.1.
#[test]
fn the_pc_as_a_source_is_the_next_word() {
    let r = registers(msp430_asm!("mov pc, r5\n jmp ."));
    assert_eq!(r.r[5], 0xC002);
}

/// Writing an odd value to the PC or SP leaves bit 0 clear: it "is aligned
/// to even addresses". SLAU144K sections 3.2.1 and 3.2.2, figures 3-2 and
/// 3-3.
#[test]
fn sp_keeps_bit_0_clear() {
    let r = registers(msp430_asm!("mov #0x0401, sp\n jmp ."));
    assert_eq!(r.sp(), 0x0400);
}

/// SR's bits 15 to 9 are reserved, and hold 0. SLAU144K section 3.2.3,
/// figure 3-6.
#[test]
fn sr_holds_only_its_nine_bits() {
    let r = registers(msp430_asm!("mov #0xfe07, sr\n jmp ."));
    assert_eq!(r.sr(), 0x0007);
}
