//! AND, BIC, BIS, BIT and XOR, the shifts and rotations, SWPB and SXT,
//! and the emulated instructions made of them. SLAU144K section 3.4.6.

use microsim_asm::msp430_asm;

use super::{byte, registers, run};
use crate::flag::{C, N, V, Z};

/// The status bits V, N, Z and C in `sr`.
fn status(sr: u16) -> u16 {
    sr & (V | N | Z | C)
}

/// AND: "src .AND. dst → dst", with C set if the result is not zero and V
/// reset. SLAU144K section 3.4.6.4.
#[test]
fn and_masks_the_destination() {
    let r = registers(msp430_asm!(
        "
        mov #0xaa55, r5
        mov #0x8000, sr
        and #0xff0f, r5
        mov sr, r6
        jmp .
        "
    ));
    assert_eq!((r.r[5], status(r.r[6])), (0xAA05, N | C));
}

/// BIT sets the status bits of AND and leaves the destination as it is.
/// SLAU144K section 3.4.6.7.
#[test]
fn bit_tests_without_storing() {
    let r = registers(msp430_asm!("mov #0x0010, r5\n bit #0x0008, r5\n mov sr, r6\n jmp ."));
    assert_eq!((r.r[5], status(r.r[6])), (0x0010, Z));
}

/// BIC: ".NOT.src .AND. dst → dst", and BIS: "src .OR. dst → dst", neither
/// touching the status bits. SLAU144K sections 3.4.6.5 and 3.4.6.6.
#[test]
fn bic_and_bis_clear_and_set_bits_without_status() {
    let r = registers(msp430_asm!(
        "
        mov #0xffff, r5
        mov #0, r6
        setz
        bic #0x00f0, r5
        bis #0x0300, r6
        mov sr, r7
        jmp .
        "
    ));
    assert_eq!((r.r[5], r.r[6], status(r.r[7])), (0xFF0F, 0x0300, Z));
}

/// XOR: C is set if the result is not zero, and V "if both operands are
/// negative". SLAU144K section 3.4.6.51.
#[test]
fn xor_sets_overflow_when_both_operands_are_negative() {
    let r = registers(msp430_asm!("mov #0x8001, r5\n xor #0x8000, r5\n mov sr, r6\n jmp ."));
    assert_eq!((r.r[5], status(r.r[6])), (0x0001, V | C));
}

/// INV is XOR #0FFFFh. SLAU144K section 3.4.6.23.
#[test]
fn inv_inverts_every_bit() {
    let r = registers(msp430_asm!("mov #0x00ff, r5\n inv r5\n jmp ."));
    assert_eq!(r.r[5], 0xFF00);
}

/// RRA shifts right, keeping the MSB, with the LSB into C and V reset.
/// SLAU144K section 3.4.6.40.
#[test]
fn rra_shifts_right_keeping_the_sign() {
    let r = registers(msp430_asm!("mov #0x8003, r5\n rra r5\n mov sr, r6\n jmp ."));
    assert_eq!((r.r[5], status(r.r[6])), (0xC001, N | C));
}

/// RRA.B shifts the low byte, and clears the high byte of a register.
/// SLAU144K sections 3.4.6.40 and 3.3.1.
#[test]
fn rra_b_shifts_the_low_byte() {
    let r = registers(msp430_asm!("mov #0x1280, r5\n rra.b r5\n jmp ."));
    assert_eq!(r.r[5], 0x00C0);
}

/// RRC shifts C into the MSB and the LSB into C. V is reset, as the
/// description says. Table 3-12 marks V as affected.
/// SLAU144K section 3.4.6.41.
#[test]
fn rrc_rotates_through_the_carry() {
    let r = registers(msp430_asm!(
        "
        mov #0x0002, r5
        setc
        rrc r5
        mov sr, r6
        jmp .
        "
    ));
    assert_eq!((r.r[5], status(r.r[6])), (0x8001, N));
}

/// RRC.B on memory rotates the byte only. SLAU144K section 3.4.6.41.
#[test]
fn rrc_b_rotates_a_byte_of_memory() {
    let m = run(msp430_asm!(
        "
        mov #0x0301, r5
        mov.b #0x01, &0x0301
        mov.b #0x77, &0x0300
        clrc
        rrc.b @r5
        mov sr, r6
        jmp .
        "
    ));
    assert_eq!((byte(&m, 0x0301), byte(&m, 0x0300)), (0x00, 0x77));
    assert_eq!(status(m.cpu.registers().r[6]), Z | C);
}

/// RLA is ADD dst,dst and RLC is ADDC dst,dst. SLAU144K sections 3.4.6.38
/// and 3.4.6.39.
#[test]
fn rla_and_rlc_shift_left() {
    let r = registers(msp430_asm!(
        "
        mov #0x4001, r5
        rla r5
        mov sr, r6
        mov #0x0001, r7
        setc
        rlc r7
        jmp .
        "
    ));
    assert_eq!((r.r[5], status(r.r[6]), r.r[7]), (0x8002, V | N, 0x0003));
}

/// SWPB swaps the bytes of a word and leaves the status bits. SLAU144K
/// section 3.4.6.48.
#[test]
fn swpb_swaps_the_bytes() {
    let r = registers(msp430_asm!("mov #0x1234, r5\n setz\n swpb r5\n mov sr, r6\n jmp ."));
    assert_eq!((r.r[5], status(r.r[6])), (0x3412, Z));
}

/// SXT copies bit 7 into bits 8 to 15. C is set if the result is not zero
/// and V reset. SLAU144K section 3.4.6.49.
#[test]
fn sxt_extends_the_sign_of_the_low_byte() {
    let r = registers(msp430_asm!(
        "
        mov #0x1280, r5
        sxt r5
        mov #0xff7f, r6
        sxt r6
        mov sr, r7
        jmp .
        "
    ));
    assert_eq!((r.r[5], r.r[6], status(r.r[7])), (0xFF80, 0x007F, C));
}

/// CLR is MOV #0, and CLR.B clears a byte of memory. SLAU144K section
/// 3.4.6.10.
#[test]
fn clr_clears_the_destination() {
    let m = run(msp430_asm!(
        "
        mov #0x1234, r5
        clr r5
        mov #0x5555, &0x0300
        clr.b &0x0301
        jmp .
        "
    ));
    assert_eq!(m.cpu.registers().r[5], 0);
    assert_eq!((byte(&m, 0x0300), byte(&m, 0x0301)), (0x55, 0x00));
}

/// SETC, SETN, SETZ, CLRC, CLRN and CLRZ are BIS and BIC on SR, with the
/// constant generator's #1, #4 and #2. SLAU144K sections 3.4.6.11 to
/// 3.4.6.13 and 3.4.6.43 to 3.4.6.45.
#[test]
fn the_status_bits_are_set_and_cleared_one_by_one() {
    let r = registers(msp430_asm!(
        "
        setc
        setn
        setz
        mov sr, r5
        clrc
        mov sr, r6
        clrn
        mov sr, r7
        clrz
        mov sr, r8
        jmp .
        "
    ));
    assert_eq!(r.r[5..9], [N | Z | C, N | Z, Z, 0]);
}
