//! The MSP430FR2433's 32-bit hardware multiplier. SLAU445I chapter 16.
//!
//! The registers are at 04C0h, SLASE59F table 6-41, at the offsets of
//! SLAU445I table 16-7: MPY 04C0h, MPYS 04C2h, MAC 04C4h, MACS 04C6h, OP2
//! 04C8h, RESLO 04CAh, RESHI 04CCh, SUMEXT 04CEh, MPY32L 04D0h, MPY32H 04D2h,
//! MPYS32L 04D4h, MPYS32H 04D6h, MACS32L 04DCh, OP2L 04E0h, OP2H 04E2h, RES0
//! to RES3 04E4h to 04EAh and MPY32CTL0 04ECh.

use microsim_asm::msp430_asm;
use microsim_core::PeripheralFault;

use crate::fr2xx::chip::Standalone;
use crate::fr2xx::chip::tests::{fault, named, r, run};

/// Registers `first` to `last` of the core.
fn regs(mcu: &Standalone, first: usize, last: usize) -> Vec<u32> {
    (first..=last).map(|n| r(mcu, n)).collect()
}

/// The fault that the program `elf` stops with, as undefined in the MPY32.
fn undefined(elf: &[u8]) -> &'static str {
    match fault(elf) {
        microsim_core::ComponentFault::Peripheral { peripheral, fault } => {
            assert_eq!(peripheral, "MPY32");
            match fault {
                PeripheralFault::Undefined { what } => what,
                other => panic!("{other:?}"),
            }
        }
        other => panic!("{other:?}"),
    }
}

// ---- operations ----

/// MPY multiplies two unsigned 16-bit operands into RESLO and RESHI, the
/// same as RES0 and RES1, table 16-8. SUMEXT "is always 0000h" and "MPYC is
/// always 0", table 16-4. Section 16.2.3's 16x16 example.
#[test]
fn mpy_multiplies_unsigned_words() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x1234, &0x04c0
         mov #0x5678, &0x04c8
         mov &0x04ca, r4
         mov &0x04cc, r5
         mov &0x04e4, r6
         mov &0x04e6, r7
         mov &0x04ce, r8
         mov &0x04ec, r9
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 9), [0x0060, 0x0626, 0x0060, 0x0626, 0x0000, 0x0000]);
}

/// MPYS multiplies signed operands, and for a negative result "SUMEXT
/// contains the extended sign" 0FFFFh and MPYC is 1, table 16-4. MPY32CTL0
/// gives MPYS as MPYMx 01b, table 16-9.
#[test]
fn mpys_multiplies_signed_words() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xfffe, &0x04c2
         mov #3, &0x04c8
         mov &0x04ca, r4
         mov &0x04cc, r5
         mov &0x04ce, r6
         mov &0x04ec, r7
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 7), [0xFFFA, 0xFFFF, 0xFFFF, 0x0011]);
}

/// "Accessing the multiplier with a byte instruction during a signed
/// operation automatically causes a sign extension of the byte", section
/// 16.2.1, and an unsigned one does not.
#[test]
fn bytes_are_extended_with_their_sign_only_for_signed_operations() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov.b #0x82, &0x04c2
         mov.b #0x02, &0x04c8
         mov &0x04ca, r4
         mov &0x04cc, r5
         mov.b #0x82, &0x04c0
         mov.b #0x02, &0x04c8
         mov &0x04ca, r6
         mov &0x04cc, r7
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 7), [0xFF04, 0xFFFF, 0x0104, 0x0000]);
}

/// Section 16.2.3's 32x32 example: MPY32L and MPY32H, then OP2L and OP2H,
/// give the 64-bit product in RES0 to RES3.
#[test]
fn mpy32_multiplies_32_bit_operands() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x1234, &0x04d0
         mov #0x1234, &0x04d2
         mov #0x5678, &0x04e0
         mov #0x5678, &0x04e2
         mov &0x04e4, r4
         mov &0x04e6, r5
         mov &0x04e8, r6
         mov &0x04ea, r7
         mov &0x04ec, r8
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 8), [0x0060, 0x06E6, 0x0CAC, 0x0626, 0x00C0]);
}

/// Section 16.2.5's 32x24 multiplication: OP2H written as a byte is the
/// upper byte of a 24-bit operand. "R6 = 00E97h", "R7 = 0A6EAh", "R8 =
/// 04F06h", "R9 = 0000Dh".
#[test]
fn a_byte_to_op2h_is_the_top_of_a_24_bit_operand() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x52c5, &0x04d0
         mov #0x6153, &0x04d2
         mov #0x01ab, &0x04e0
         mov.b #0x23, &0x04e2
         nop
         nop
         nop
         nop
         nop
         mov &0x04e4, r6
         mov &0x04e6, r7
         mov &0x04e8, r8
         mov &0x04ea, r9
         jmp ."
    ));
    assert_eq!(regs(&mcu, 6, 9), [0x0E97, 0xA6EA, 0x4F06, 0x000D]);
}

/// A signed 32x16 multiplication is "appropriately sign extended" to 64
/// bits, section 16.2.2: 12341234h negated, from MPYS32L and MPYS32H, times
/// 5678h.
#[test]
fn mpys32_extends_its_result_with_the_sign() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xedcc, &0x04d4
         mov #0xedcb, &0x04d6
         mov #0x5678, &0x04c8
         nop
         nop
         nop
         mov &0x04e4, r4
         mov &0x04e6, r5
         mov &0x04e8, r6
         mov &0x04ea, r7
         mov &0x04ce, r8
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 8), [0xFFA0, 0xF979, 0xF9D9, 0xFFFF, 0xFFFF]);
}

/// "If MPY32H is written first followed by MPY32L, the multiplication
/// ignores MPY32H and assumes a 16-bit-wide OP1", section 16.2.1.
#[test]
fn op1_is_32_bits_wide_only_if_its_high_word_comes_last() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x1234, &0x04d2
         mov #0x0002, &0x04d0
         mov #0x0003, &0x04c8
         mov &0x04ca, r4
         mov &0x04cc, r5
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 5), [0x0006, 0x0000]);
}

/// MAC adds the product to RESLO and RESHI, and "SUMEXT contains the carry
/// of the result", as does MPYC, table 16-4.
#[test]
fn mac_accumulates_with_its_carry() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0xffff, &0x04ca
         mov #0xffff, &0x04cc
         mov #2, &0x04c4
         mov #3, &0x04c8
         mov &0x04ca, r4
         mov &0x04cc, r5
         mov &0x04ce, r6
         mov &0x04ec, r7
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 7), [0x0005, 0x0000, 0x0001, 0x0021]);
}

/// MACS adds a signed product, and "SUMEXT contains the extended sign of the
/// result" while "MPYC contains the carry of the result", table 16-4: 1 +
/// (-2 x 3) is -5, without a carry.
#[test]
fn macs_accumulates_signed_products() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #1, &0x04ca
         mov #0, &0x04cc
         mov #0xfffe, &0x04c6
         mov #3, &0x04c8
         mov &0x04ca, r4
         mov &0x04cc, r5
         mov &0x04ce, r6
         mov &0x04ec, r7
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 7), [0xFFFB, 0xFFFF, 0xFFFF, 0x0030]);
}

/// OP1 stays for successive operations: "It is not necessary to rewrite the
/// OP1 value", section 16.2.1.
#[test]
fn op1_stays_for_the_next_operation() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #7, &0x04c0
         mov #3, &0x04c8
         mov #5, &0x04c8
         mov &0x04ca, r4
         mov &0x04c0, r5
         mov &0x04c8, r6
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 6), [35, 7, 5]);
}

/// "Writing to OP2H without a preceding write to OP2L is ignored", section
/// 16.2.1.
#[test]
fn op2h_without_op2l_is_ignored() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #7, &0x04c0
         mov #3, &0x04c8
         mov #5, &0x04e2
         mov &0x04ca, r4
         jmp ."
    ));
    assert_eq!(r(&mcu, 4), 21);
}

// ---- fractional numbers and saturation ----

/// With MPYFRAC, two Q15 numbers give a Q31 result: "Reading the result
/// register RES1 gives the result as 16-bit Q15 number", section 16.2.4.1.
/// 0.5 x 0.5 is 0.25, 2000h. Clearing MPYFRAC reads the unshifted result.
/// The shift carries bit 15 of RES0 into RES1.
#[test]
fn mpyfrac_reads_the_result_shifted_left() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x0004, &0x04ec
         mov #0x4000, &0x04c2
         mov #0x4000, &0x04c8
         mov &0x04e6, r4
         mov &0x04ce, r5
         bic #0x0004, &0x04ec
         mov &0x04e6, r6
         bis #0x0004, &0x04ec
         mov #0x8000, &0x04c0
         mov #0x0001, &0x04c8
         mov &0x04e4, r7
         mov &0x04e6, r8
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 8), [0x2000, 0x0000, 0x1000, 0x0000, 0x0001]);
}

/// Section 16.2.4.2's example of saturation in fractional mode: "R6 =
/// 0FFFFh", "R7 = 07FFFh".
#[test]
fn saturation_in_fractional_mode_gives_the_most_positive_result() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x000c, &0x04ec
         mov #0, &0x04ea
         mov #0, &0x04e8
         mov #0x7fff, &0x04e6
         mov #0xfa60, &0x04e4
         mov.b #0x50, &0x04c6
         mov.b #0x12, &0x04c8
         mov &0x04e4, r6
         mov &0x04e6, r7
         jmp ."
    ));
    assert_eq!(regs(&mcu, 6, 7), [0xFFFF, 0x7FFF]);
}

/// Section 16.2.5: a 16x16 MACS after a 32x24 MPY starts from the saturated
/// result, "R6 = 0FFFFh", "R7 = 07FFFh".
#[test]
fn macs_starts_from_the_saturated_result() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x0008, &0x04ec
         mov #0x52c5, &0x04d0
         mov #0x6153, &0x04d2
         mov #0x01ab, &0x04e0
         mov.b #0x23, &0x04e2
         nop
         nop
         nop
         nop
         nop
         mov &0x04e4, r6
         mov &0x04e6, r7
         mov &0x04e8, r8
         mov &0x04ea, r9
         mov #0xccc3, &0x04c6
         mov #0xffb6, &0x04c8
         mov &0x04ca, r10
         mov &0x04cc, r11
         jmp ."
    ));
    assert_eq!(regs(&mcu, 6, 11), [0x0E97, 0xA6EA, 0x4F06, 0x000D, 0xFFFF, 0x7FFF]);
}

/// Section 16.2.5: with MPYC set, a zero result saturates to the most
/// negative one before MACS adds to it, "R6 = 00000h", "R7 = 08000h".
#[test]
fn mpyc_set_saturates_a_zero_result_before_macs() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0, &0x04ea
         mov #0, &0x04e8
         mov #0, &0x04e6
         mov #0, &0x04e4
         mov #0x0009, &0x04ec
         mov.b #0x82, &0x04c6
         mov.b #0x4f, &0x04c8
         mov &0x04e4, r6
         mov &0x04e6, r7
         jmp ."
    ));
    assert_eq!(regs(&mcu, 6, 7), [0x0000, 0x8000]);
}

/// "Using the saturation mode in MAC or MACS operations that mix 16x16
/// operations with 32x32, 16x32, or 32x16 operations leads to unpredictable
/// results", section 16.2.4.2.
#[test]
fn saturated_mac_mixing_result_widths_faults() {
    let what = undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0, &0x04ca
         mov #0, &0x04cc
         mov #0x0008, &0x04ec
         mov #2, &0x04c4
         mov #3, &0x04c8
         mov #2, &0x04d8
         mov #0, &0x04da
         mov #3, &0x04c8
         jmp ."
    ));
    assert!(what.contains("unpredictable"), "{what}");
}

// ---- timing ----

/// RES0 depends on OP2L alone and is ready 3 cycles after it, table 16-1,
/// before OP2H is written.
#[test]
fn res0_is_ready_before_op2h() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #3, &0x04d0
         mov #5, &0x04e0
         nop
         nop
         nop
         mov &0x04e4, r4
         jmp ."
    ));
    assert_eq!(r(&mcu, 4), 15);
}

/// RES1 to RES3 of an operation that OP2L started wait for OP2H, table
/// 16-1.
#[test]
fn reading_res1_between_op2l_and_op2h_faults() {
    let what = undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #3, &0x04d0
         mov #5, &0x04e0
         nop
         nop
         nop
         mov &0x04e4, r4
         mov &0x04e6, r5
         jmp ."
    ));
    assert!(what.contains("between OP2L and OP2H"), "{what}");
}

/// Section 16.2.6's sequences: one NOP before RES0 of a 16x16 operation, and
/// one more before RES1 of a 32x16 one, which RES2 then follows at once.
#[test]
fn indirect_reads_after_the_nops_of_section_16_2_6_run() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x04e4, r5
         mov #3, &0x04c0
         mov #5, &0x04c8
         nop
         mov @r5+, r6
         mov @r5, r7
         mov #0x04e4, r5
         mov #0x0003, &0x04d0
         mov #0x0001, &0x04d2
         mov #0x0002, &0x04c8
         nop
         mov @r5+, r8
         nop
         mov @r5+, r9
         mov @r5, r10
         jmp ."
    ));
    assert_eq!(regs(&mcu, 6, 10), [15, 0, 6, 2, 0]);
}

/// "Writing OP2 or OP2L aborts any ongoing calculation and starts a new
/// operation. Results that are not ready at that time are also invalid",
/// section 16.2.1: RES3 of a 32x32 operation, 11 cycles after OP2L, is not
/// ready as OP1 changes.
#[test]
fn changing_an_operand_during_a_calculation_invalidates_its_result() {
    let what = undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #2, &0x04d0
         mov #0, &0x04d2
         mov #3, &0x04e0
         mov #0, &0x04e2
         mov #5, &0x04d0
         nop
         nop
         nop
         nop
         nop
         nop
         mov &0x04ea, r4
         jmp ."
    ));
    assert!(what.contains("invalid"), "{what}");
}

/// "The result registers must not be modified by the user software after
/// writing the second operand into OP2 or OP2L until the initiated operation
/// is completed", section 16.2.2: here before OP2H completes it.
#[test]
fn writing_a_result_during_a_calculation_faults() {
    let what = undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #2, &0x04d0
         mov #3, &0x04e0
         mov #0, &0x04ea
         jmp ."
    ));
    assert!(what.contains("before the operation completes"), "{what}");
}

/// MPYDLYWRTEN delays the core's writes until the result is ready, table
/// 16-9, which the model does not: here a write to OP1 between OP2L and
/// OP2H.
#[test]
fn a_write_that_mpydlywrten_delays_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x0100, &0x04ec
         mov #2, &0x04d0
         mov #3, &0x04e0
         mov #4, &0x04d0
         jmp ."
    );
    let what = "a write to the MPY32 that MPYDLYWRTEN delays until the result is ready";
    assert_eq!(fault(elf), named("MPY32", PeripheralFault::Unmodelled { what }));
}

// ---- registers ----

/// MPY32CTL0's fields read 0 after a reset, table 16-9, while the other
/// registers are undefined, table 16-7.
#[test]
fn only_mpy32ctl0_is_known_after_a_reset() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x04ec, r4
         jmp ."
    ));
    assert_eq!(r(&mcu, 4), 0);
    let what = undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov &0x04e4, r4
         jmp ."
    ));
    assert!(what.contains("nothing has written"), "{what}");
}

/// Figure 16-5 fills only RES0 and RES1 for a 16x16 operation, while
/// section 16.2.2 has "The multiplication result is always 64 bits wide".
#[test]
fn res2_after_a_16x16_operation_faults() {
    let what = undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #3, &0x04c0
         mov #5, &0x04c8
         nop
         mov &0x04e8, r4
         jmp ."
    ));
    assert!(what.contains("RES2 or RES3"), "{what}");
}

/// Table 16-7 gives SUMEXT as read only.
#[test]
fn writing_sumext_faults() {
    let what = undefined(msp430_asm!(cpu = "msp430x", base = "0xc400", "mov #0, &0x04ce\n jmp ."));
    assert!(what.contains("SUMEXT"), "{what}");
}

/// Section 16.2.1 describes bytes only as 8-bit operands and as the top of
/// 24-bit ones.
#[test]
fn a_byte_to_the_upper_byte_of_an_operand_faults() {
    let what =
        undefined(msp430_asm!(cpu = "msp430x", base = "0xc400", "mov.b #1, &0x04c1\n jmp ."));
    assert!(what.contains("upper byte"), "{what}");
}

/// The save and restore of section 16.2.7.1 gives back the result, the
/// operands and MPY32CTL0 as they were.
#[test]
fn the_save_and_restore_of_section_16_2_7_1_keeps_the_state() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x3000, sp
         mov #0x1234, &0x04d4
         mov #0x0001, &0x04d6
         mov #0x5678, &0x04e0
         mov #0x0002, &0x04e2
         nop
         nop
         nop
         nop
         nop
         nop
         push &0x04ec
         bic #0x000c, &0x04ec
         push &0x04ea
         push &0x04e8
         push &0x04e6
         push &0x04e4
         push &0x04d2
         push &0x04d0
         push &0x04e2
         push &0x04e0
         mov #9, &0x04c0
         mov #9, &0x04c8
         pop &0x04e0
         pop &0x04e2
         pop &0x04d0
         pop &0x04d2
         pop &0x04e4
         pop &0x04e6
         pop &0x04e8
         pop &0x04ea
         pop &0x04ec
         mov &0x04e4, r4
         mov &0x04e6, r5
         mov &0x04e8, r6
         mov &0x04ea, r7
         mov &0x04ec, r8
         jmp ."
    ));
    let product = 0x0001_1234u64 * 0x0002_5678;
    let words: Vec<u32> = (0..4).map(|n| (product >> (16 * n)) as u32 & 0xFFFF).collect();
    assert_eq!(regs(&mcu, 4, 7), words);
    assert_eq!(r(&mcu, 8), 0x00D0);
}

/// "In case of multiplying -1.0 x -1.0 in fractional mode, the result of
/// +1.0 is out of range, thus, the saturated result gives the most positive
/// result", section 16.2.4.2, as figure 16-4 decides from bits 15 and 14 of
/// the unshifted RES1.
#[test]
fn minus_one_squared_saturates_in_fractional_mode() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x000c, &0x04ec
         mov #0x8000, &0x04c2
         mov #0x8000, &0x04c8
         mov &0x04e4, r4
         mov &0x04e6, r5
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 5), [0xFFFF, 0x7FFF]);
}

/// Figure 16-4's fractional underflow: MPYC set and bit 15 of the unshifted
/// RES1 set, but bit 14 clear, gives the most negative result. -0.5 plus
/// -1.0 x 2^-15, as MACS from C0000000h with MPYC, leaves BFFF8000h.
#[test]
fn a_fractional_underflow_saturates_to_the_most_negative_result() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0, &0x04e4
         mov #0xc000, &0x04e6
         mov #0x000d, &0x04ec
         mov #0x8000, &0x04c6
         mov #0x0001, &0x04c8
         mov &0x04e4, r4
         mov &0x04e6, r5
         bic #0x000c, &0x04ec
         mov &0x04e6, r6
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 6), [0x0000, 0x8000, 0xBFFF]);
}

/// With MPYFRAC, "SUMEXT register contains the sign extended bits 32 and 33
/// of the shifted result", MPYC and bit 15 of the unshifted RES1, figure
/// 16-5: 0001h for MPY's FFFE0001h, and FFFEh for a MAC that carried into
/// 00000000h.
#[test]
fn mpyfrac_gives_sumext_from_mpyc_and_the_top_bit() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #0x0004, &0x04ec
         mov #0xffff, &0x04c0
         mov #0xffff, &0x04c8
         mov &0x04ce, r4
         mov #0xffff, &0x04ca
         mov #0xffff, &0x04cc
         mov #1, &0x04c4
         mov #1, &0x04c8
         mov &0x04ce, r5
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 5), [0x0001, 0xFFFE]);
}

/// OP2H completes only the operation that OP2L started: written again after
/// it completed, it is ignored, section 16.2.1.
#[test]
fn op2h_after_a_completed_operation_is_ignored() {
    let mcu = run(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #2, &0x04c0
         mov #3, &0x04e0
         mov #1, &0x04e2
         nop
         nop
         nop
         nop
         mov #5, &0x04e2
         nop
         nop
         nop
         nop
         mov &0x04e4, r4
         mov &0x04e6, r5
         jmp ."
    ));
    assert_eq!(regs(&mcu, 4, 5), [6, 2]);
}

/// The register that OP1's low word went to selects the operation, section
/// 16.2.1, so a high word to another operation's register is undefined.
#[test]
fn a_high_word_of_op1_for_another_operation_faults() {
    let what = undefined(msp430_asm!(
        cpu = "msp430x",
        base = "0xc400",
        "mov #2, &0x04d0
         mov #0, &0x04d6
         jmp ."
    ));
    assert!(what.contains("another operation"), "{what}");
}
