//! The addressing modes, with 16-bit and 20-bit indexes, addresses and
//! immediates. SLAU445I section 4.4.

use microsim_asm::msp430_asm;

use super::{r, registers, run, what, word};

/// An index added to a register in the lower 64 KB stays there: the sum
/// is cut to 16 bits. 0300h + 0FF00h is 0200h, not 10200h. SLAU445I
/// section 4.4.2.1.
#[test]
fn an_index_to_a_register_below_64k_wraps_in_16_bits() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mov.b #0x32, &0x0200
         movx.b #0x45, &0x10200
         mov #0x0300, r5
         mov.b 0xff00(r5), r6
         jmp ."
    );
    assert_eq!(r(elf, 6), 0x32);
}

/// An index added to a register above the lower 64 KB is sign extended,
/// and the sum is 20 bits: 10300h + 0FF00h is 10200h. SLAU445I section
/// 4.4.2.2.
#[test]
fn an_index_to_a_register_above_64k_is_sign_extended() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mov.b #0x32, &0x0200
         movx.b #0x45, &0x10200
         mova #0x10300, r5
         mov.b 0xff00(r5), r6
         jmp ."
    );
    assert_eq!(r(elf, 6), 0x45);
}

/// SLAU445I section 4.4.2.3's example: ADDX.A 12346h(R5),32100h(R6) with
/// R5 at 23456h and R6 at 45678h adds the address-word at 3579Ch to the
/// one at 77778h.
#[test]
fn an_extended_index_has_20_bits() {
    let m = run(msp430_asm!(
        cpu = "msp430x",
        "movx.a #0x65432, &0x3579c
         movx.a #0x12345, &0x77778
         mova #0x23456, r5
         mova #0x45678, r6
         addx.a 0x12346(r5), 0x32100(r6)
         jmp ."
    ));
    assert_eq!((word(&m, 0x77778), word(&m, 0x7777A)), (0x7777, 0x0007));
}

/// Symbolic mode runs from the PC's 20 bits above the lower 64 KB: the
/// index is sign extended and added to the address of its word. SLAU445I
/// section 4.4.3.2.
#[test]
fn symbolic_mode_above_64k_adds_to_the_20_bit_pc() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "bra #up
         .section .upper, \"ax\"
         up: mov data, r5
         jmp .
         data: .word 0x1234"
    );
    assert_eq!(r(elf, 5), 0x1234);
}

/// An absolute address of an MSP430 instruction is 16 bits, and one of an
/// extended instruction 20, with bits 19 to 16 in the extension word.
/// SLAU445I sections 4.4.4.1 and 4.4.4.2.
#[test]
fn an_extended_absolute_address_has_20_bits() {
    let m = run(msp430_asm!(
        cpu = "msp430x",
        "mov #0x1111, &0x2346
         movx #0x2222, &0x12346
         mov &0x2346, r5
         movx &0x12346, r6
         jmp ."
    ));
    let r = m.cpu.registers().r;
    assert_eq!((r[5], r[6]), (0x1111, 0x2222));
}

/// An immediate of an extended instruction has 20 bits, SLAU445I section
/// 4.4.7.2's example: ADDX.A #23456h.
#[test]
fn an_extended_immediate_has_20_bits() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova #0x11111, r5
         addx.a #0x23456, r5
         jmp ."
    );
    assert_eq!(r(elf, 5), 0x34567);
}

/// @Rn and @Rn+ always use the register's 20 bits, even in an MSP430
/// instruction. SLAU445I sections 4.4.5 and 4.4.6.
#[test]
fn indirect_modes_use_the_register_s_20_bits() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "movx #0xabcd, &0x12340
         movx #0x1234, &0x12342
         mova #0x12340, r5
         mov @r5, r6
         mov @r5+, r7
         mov @r5+, r8
         jmp ."
    );
    let r = registers(elf).r;
    assert_eq!((r[6], r[7], r[8], r[5]), (0xABCD, 0xABCD, 0x1234, 0x12344));
}

/// @Rn+ increments by 1 for a byte, 2 for a word and 4 for an
/// address-word, SP by 2 for a byte too. SLAU445I sections 4.4.6 and
/// 4.6.3.20.
#[test]
fn autoincrement_goes_by_the_operand_s_size() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mov #0x0400, sp
         mov #0x0300, r5
         mov #0x0300, r6
         mov #0x0300, r7
         mov.b @r5+, r8
         mov @r6+, r8
         movx.a @r7+, r8
         popx.b r8
         jmp ."
    );
    let r = registers(elf);
    assert_eq!((r.r[5], r.r[6], r.r[7], r.sp()), (0x0301, 0x0302, 0x0304, 0x0402));
}

/// An address-word in memory is two words, the low one first, and the
/// second has bits 19 to 16 in its low bits: a write clears its others,
/// and a read ignores them. SLAU445I figure 4-30.
#[test]
fn an_address_word_in_memory_is_two_words() {
    let m = run(msp430_asm!(
        cpu = "msp430x",
        "mov #0xffff, &0x0302
         movx.a #0x12345, &0x0300
         mov #0xfff6, &0x0306
         mov #0x789a, &0x0304
         movx.a &0x0304, r5
         jmp ."
    ));
    assert_eq!((word(&m, 0x0300), word(&m, 0x0302)), (0x2345, 0x0001));
    assert_eq!(m.cpu.registers().r[5], 0x6789A);
}

/// A word access at an odd address faults: SLAU445I does not say what one
/// does.
#[test]
fn a_word_access_at_an_odd_address_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova #0x10301, r5
         mov @r5, r6
         jmp ."
    );
    assert_eq!(what(elf), "a word access at an odd address");
}

/// R3 as an indexed destination faults, as for the MSP430 CPU: SLAU445I
/// table 4-2 gives R3 with As only.
#[test]
fn r3_as_an_indexed_destination_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "; mov r5, 2(r3), which gas does not take
         .word 0x4583, 0x0002
         jmp ."
    );
    assert_eq!(what(elf), "R3 as an indexed destination");
}
