//! The registers: 20 bits wide, and what byte and word writes leave of
//! them. SLAU445I section 4.3.

use microsim_asm::msp430_asm;

use super::{r, registers, what};

/// "Any byte-write to a CPU register clears bits 19:8. Any word-write to a
/// register clears bits 19:16." SLAU445I section 4.3.5.
#[test]
fn byte_and_word_writes_clear_the_bits_above_them() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova #0x12345, r5
         mova #0x12345, r6
         mova #0x12345, r7
         mov.b #0x67, r5
         mov #0x6789, r6
         movx.a #0x6789a, r7
         jmp ."
    );
    let r = registers(elf).r;
    assert_eq!((r[5], r[6], r[7]), (0x00067, 0x06789, 0x6789A));
}

/// SLAU445I section 4.4.1's examples: BIS.W R5,R6 clears R6.19:16, and
/// BISX.A R5,R6 ORs all 20 bits.
#[test]
fn bis_w_clears_bits_19_to_16_and_bisx_a_keeps_them() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova #0xaa550, r5
         mova #0x11111, r6
         mova #0x11111, r7
         bis.w r5, r6
         bisx.a r5, r7
         jmp ."
    );
    let r = registers(elf).r;
    assert_eq!((r[6], r[7]), (0x0B551, 0xBB551));
}

/// SXT in a register extends bit 7 through bit 19. SLAU445I sections 4.3.5
/// and 4.6.2.49.
#[test]
fn sxt_in_a_register_extends_through_bit_19() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mov.b #0x80, r5
         sxt r5
         mova #0x12345, r6
         sxt r6
         jmp ."
    );
    let r = registers(elf).r;
    assert_eq!((r[5], r[6]), (0xFFF80, 0x00045));
}

/// SWPB in a register clears its bits 19 to 16. SLAU445I section 4.6.2.48,
/// with SWPBX.W's example of section 4.6.3.34: 23456h becomes 05634h.
#[test]
fn swpb_in_a_register_clears_bits_19_to_16() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova #0x23456, r5
         swpb r5
         jmp ."
    );
    assert_eq!(r(elf, 5), 0x05634);
}

/// R3 with As = 11 gives -1 as wide as the operand: FFh, FFFFh or FFFFFh.
/// SLAU445I table 4-2.
#[test]
fn the_constant_minus_1_is_as_wide_as_the_operand() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mov.b #-1, r5
         mov #-1, r6
         movx.a #-1, r7
         jmp ."
    );
    let r = registers(elf).r;
    assert_eq!((r[5], r[6], r[7]), (0xFF, 0xFFFF, 0xF_FFFF));
}

/// The PC and SP hold 20 bits, the PC from an address-word move to it.
/// SLAU445I sections 4.3.1 and 4.3.2.
#[test]
fn the_pc_and_sp_hold_20_bits() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova #0x12344, sp
         bra #up
         .section .upper, \"ax\"
         up: jmp ."
    );
    let r = registers(elf);
    assert_eq!((r.sp(), r.pc()), (0x12344, 0x10000));
}

/// "Do not write 20-bit values to the SR. Unpredictable operation can
/// result." SLAU445I section 4.3.3.
#[test]
fn an_address_word_write_to_sr_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova r5, r2
         jmp ."
    );
    assert_eq!(what(elf), "SR as a byte or address-word register");
}

/// SR "can only be used in register mode addressed with word
/// instructions". SLAU445I section 4.3.3.
#[test]
fn sr_as_an_address_word_source_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "movx.a r2, r5
         jmp ."
    );
    assert_eq!(what(elf), "SR as a byte or address-word register");
}
