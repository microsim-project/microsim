//! The extension word: repeats, ZC, and the size it gives. SLAU445I
//! section 4.5.2.

use microsim_asm::msp430_asm;
use microsim_core::ComponentFault;

use super::{cycles, fault, r, registers, run, what, word};
use crate::flag::C;

/// "RPT #4 RRAX.A R5" divides the signed 20-bit R5 by 16, in 5 cycles: n +
/// 1 for n times. SLAU445I section 4.6.3.26 and table 4-17.
#[test]
fn rpt_repeats_an_instruction_in_register_mode() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova #0x80010, r5
         rpt #4 { rrax.a r5
         jmp ."
    );
    assert_eq!(r(elf, 5), 0xF8001);
    assert_eq!(cycles(elf)[1], 5);
}

/// With # set, bits 3 to 0 of the register the extension word names give
/// the count less 1. SLAU445I table 4-11.
#[test]
fn rpt_takes_the_count_from_a_register() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mov #0xfff3, r4
         mov #1, r5
         rpt r4 { rlax r5
         jmp ."
    );
    assert_eq!(r(elf, 5), 16);
    assert_eq!(cycles(elf)[2], 5);
}

/// RRUX shifts in zeros: ZC has the instruction take the carry as 0, in
/// each repetition. "RPT #12 RRUX.W R6" is R6 >> 12, and C is the last bit
/// shifted out. SLAU445I sections 4.6.3.30 and 4.5.2.1, table 4-11.
#[test]
fn zc_has_each_repetition_take_the_carry_as_0() {
    let m = run(msp430_asm!(
        cpu = "msp430x",
        "mov #0xffff, r6
         setc
         rpt #12 { rrux.w r6
         jmp ."
    ));
    let r = m.cpu.registers();
    assert_eq!((r.r[6], r.sr() & C), (0x000F, C));
}

/// ZC takes the carry as 0 for ADDCX too. SLAU445I table 4-11.
#[test]
fn zc_takes_the_carry_as_0_for_addcx() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mov #1, r5
         mov #2, r6
         setc
         ; addcx r5, r6 with ZC
         .word 0x1940, 0x6506
         jmp ."
    );
    assert_eq!(r(elf, 6), 3);
}

/// The extension word's A/L bit and the instruction's B/W bit give the
/// size: 11 a byte, 10 a word and 01 an address-word. SLAU445I table 4-12.
#[test]
fn a_l_and_b_w_give_the_size() {
    let m = run(msp430_asm!(
        cpu = "msp430x",
        "mova #0x12345, r5
         mov #0xffff, &0x0300
         mov #0xffff, &0x0302
         movx.b r5, &0x0300
         movx.w r5, &0x0302
         movx.a r5, &0x0304
         jmp ."
    ));
    assert_eq!(word(&m, 0x0300), 0xFF45);
    assert_eq!(word(&m, 0x0302), 0x2345);
    assert_eq!((word(&m, 0x0304), word(&m, 0x0306)), (0x2345, 0x0001));
}

/// An extended instruction sets the status bits of its size: C from bit
/// 19 of an address-word, and N from its bit 19. SLAU445I section
/// 4.6.3.2.
#[test]
fn an_address_word_carries_out_of_bit_19() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova #0xfffff, r5
         addx.a #1, r5
         jmp ."
    );
    let r = registers(elf);
    assert_eq!((r.r[5], r.sr() & 0x7), (0, C | 0x2));
}

/// DADDX.A adds five BCD digits. SLAU445I section 4.6.3.11.
#[test]
fn daddx_a_adds_five_digits() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova #0x19999, r5
         clrc
         daddx.a #1, r5
         jmp ."
    );
    assert_eq!(r(elf, 5), 0x20000);
}

/// PUSHX.A pushes two words, SP going down by 4, and POPX.A pops them.
/// SLAU445I sections 4.6.3.20 and 4.6.3.21, figure 4-7.
#[test]
fn pushx_a_and_popx_a_move_two_words() {
    let m = run(msp430_asm!(
        cpu = "msp430x",
        "mov #0x0400, sp
         mova #0x12345, r5
         pushx.a r5
         popx.a r6
         pushx.a r5
         jmp ."
    ));
    assert_eq!((word(&m, 0x03FC), word(&m, 0x03FE)), (0x2345, 0x0001));
    let r = m.cpu.registers();
    assert_eq!((r.r[6], r.sp()), (0x12345, 0x03FC));
}

/// A repeated instruction that writes the PC faults: SLAU445I gives no
/// cycles for one.
#[test]
fn a_repeat_that_writes_the_pc_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "; rpt #2 { addx r5, pc
         .word 0x1841, 0x5500
         jmp ."
    );
    assert_eq!(what(elf), "a repeated instruction that writes the PC");
}

/// A repeated PUSHX faults: SLAU445I table 4-17 gives no cycles for one.
#[test]
fn a_repeated_pushx_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mov #0x0400, sp
         rpt #2 { pushx r5
         jmp ."
    );
    assert_eq!(what(elf), "a repeated PUSHX");
}

/// SWPBX and SXTX fault: SLAU445I table 4-17 gives no cycles for them.
#[test]
fn swpbx_and_sxtx_fault() {
    let swpbx = msp430_asm!(cpu = "msp430x", "swpbx.a r5\n jmp .");
    let sxtx = msp430_asm!(cpu = "msp430x", "sxtx &0x0300\n jmp .");
    for elf in [swpbx, sxtx] {
        assert_eq!(what(elf), "SWPBX or SXTX, whose cycles SLAU445I table 4-17 does not give");
    }
}

/// Reserved bits faults: bits 10, 9, 5 and 4 of an extension word in
/// register mode, and bits 5 and 4 of one otherwise. SLAU445I tables 4-11
/// and 4-12.
#[test]
fn reserved_bits_of_an_extension_word_fault() {
    let register = msp430_asm!(cpu = "msp430x", ".word 0x1a40, 0x4506\n jmp .");
    let other = msp430_asm!(cpu = "msp430x", ".word 0x1850, 0x4526\n jmp .");
    for elf in [register, other] {
        assert_eq!(what(elf), "the reserved bits of an extension word");
    }
}

/// A/L and B/W of 00 are reserved, but for SWPBX.A and SXTX.A. SLAU445I
/// table 4-12.
#[test]
fn a_l_and_b_w_of_00_fault() {
    let elf = msp430_asm!(cpu = "msp430x", ".word 0x1800, 0x4506\n jmp .");
    assert_eq!(what(elf), "the reserved A/L and B/W bits 00 of an extension word");
}

/// The extension word of an operand without a word has its bits for it
/// clear, SLAU445I figure 4-29: @R5 has none.
#[test]
fn bits_19_to_16_for_an_operand_without_a_word_fault() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "; movx @r5, r6 with source bits 19 to 16 of 1
         .word 0x18c0, 0x4526
         jmp ."
    );
    assert_eq!(what(elf), "an extension word with bits 19 to 16 for an operand without a word");
}

/// Symbolic mode in an extended instruction faults: SLAU445I section
/// 4.4.3.3, figure 4-23, counts its index from the index's word, but gas
/// from the extension word, 4 bytes before it.
#[test]
fn symbolic_mode_in_an_extended_instruction_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "movx data, r5
         jmp .
         data: .word 0x1234"
    );
    let want = "MSP430X symbolic mode, whose base SLAU445I puts at the index's word and gas at the \
                extension word";
    assert_eq!(what(elf), want);
}

/// Bits 19 to 16 of the operand of an extended single-operand instruction
/// fault: SLAU445I figure 4-31 and SLAU144K figure 4-30 put them in the
/// extension word's bits 3 to 0, but gas and GDB's simulator in bits 10 to
/// 7.
#[test]
fn bits_19_to_16_of_a_single_operand_fault() {
    let gas = msp430_asm!(cpu = "msp430x", "pushx.a #0x12345\n jmp .");
    let manual = msp430_asm!(cpu = "msp430x", ".word 0x1801, 0x1270, 0x2345\n jmp .");
    let want = "bits 19 to 16 of an MSP430X single operand, which SLAU445I puts in bits 3 to 0 of \
                the extension word and gas in bits 10 to 7";
    for elf in [gas, manual] {
        assert_eq!(what(elf), want);
    }
}

/// An extension word before a jump, CALL, RETI, an address instruction or
/// another extension word is no instruction. SLAU445I sections 4.5.2.3 and
/// 4.5.2.4.
#[test]
fn an_extension_word_before_a_jump_is_no_instruction() {
    let elf = msp430_asm!(cpu = "msp430x", ".word 0x1840, 0x3fff\n jmp .");
    assert_eq!(fault(elf), ComponentFault::InvalidOpcode { pc: 0xC000, opcode: 0x1840_3FFF });
}
