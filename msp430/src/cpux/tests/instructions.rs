//! CPUX's own instructions: the address instructions, PUSHM and POPM, and
//! RRCM, RRAM, RLAM and RRUM. SLAU445I sections 4.6.3 and 4.6.4.

use microsim_asm::msp430_asm;
use microsim_core::ComponentFault;

use super::{fault, r, registers, run, what, word};
use crate::flag::{C, N, V, Z};

/// MOVA moves 20 bits between registers and memory, as SLAU445I section
/// 4.6.4.8's examples do: an address-word is two words, the low one first.
#[test]
fn mova_moves_20_bits() {
    let m = run(msp430_asm!(
        cpu = "msp430x",
        "mova #0x12345, r12
         mova r12, &0x0300
         mov #0x0200, r9
         mova r12, 0x100(r9)
         mova 0x100(r9), r8
         mova &0x0300, r7
         mov #0x0300, r10
         mova @r10, r6
         mova @r10+, r5
         jmp ."
    ));
    assert_eq!((word(&m, 0x0300), word(&m, 0x0302)), (0x2345, 0x0001));
    let r = m.cpu.registers().r;
    assert_eq!((r[8], r[7], r[6], r[5], r[10]), (0x12345, 0x12345, 0x12345, 0x12345, 0x0304));
}

/// MOVA's 16-bit index is sign extended and added to the register's 20
/// bits: "Index: + 32 K". SLAU445I section 4.6.4.8.
#[test]
fn mova_adds_a_sign_extended_index_to_20_bits() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "movx.a #0x54321, &0x10200
         mova #0x10300, r9
         mova 0xff00(r9), r5
         jmp ."
    );
    assert_eq!(r(elf, 5), 0x54321);
}

/// ADDA, SUBA and CMPA work on 20 bits: C is the carry out of bit 19, and N
/// is bit 19. SLAU445I sections 4.6.4.1, 4.6.4.5 and 4.6.4.10.
#[test]
fn adda_suba_and_cmpa_set_the_status_bits_of_20_bits() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova #0x7ffff, r5
         adda #1, r5
         mov sr, r12
         mova #0, r6
         suba #1, r6
         mov sr, r13
         mova #0x12345, r7
         cmpa #0x12345, r7
         mov sr, r14
         jmp ."
    );
    let r = registers(elf).r;
    assert_eq!((r[5], r[12] & 0x107), (0x80000, u32::from(N | V)));
    assert_eq!((r[6], r[13] & 0x107), (0xFFFFF, u32::from(N)));
    assert_eq!((r[7], r[14] & 0x107), (0x12345, u32::from(Z | C)));
}

/// BRA, MOVA to the PC, reaches above the lower 64 KB. SLAU445I section
/// 4.6.4.2.
#[test]
fn bra_reaches_above_64k() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova #up, r5
         bra r5
         .section .upper, \"ax\"
         up: jmp ."
    );
    assert_eq!(registers(elf).pc(), 0x10000);
}

/// PUSHM.A pushes registers from Rdst down, the MSBs of each at the higher
/// address, and POPM.A pops them back from Rdst - n + 1 up. SLAU445I
/// sections 4.6.3.18 and 4.6.3.19, figure 4-7.
#[test]
fn pushm_a_and_popm_a_save_and_restore_20_bits() {
    let m = run(msp430_asm!(
        cpu = "msp430x",
        "mov #0x0400, sp
         mova #0x11111, r12
         mova #0x22222, r13
         pushm.a #2, r13
         mova #0, r12
         mova #0, r13
         popm.a #2, r13
         pushm.a #2, r13
         jmp ."
    ));
    let stack: Vec<u16> = (0..4).map(|n| word(&m, 0x03F8 + 2 * n)).collect();
    assert_eq!(stack, [0x1111, 0x0001, 0x2222, 0x0002]);
    let r = m.cpu.registers();
    assert_eq!((r.r[12], r.r[13], r.sp()), (0x11111, 0x22222, 0x03F8));
}

/// PUSHM.W pushes the registers' bits 15 to 0, and POPM.W clears bits 19
/// to 16 of those it restores. SLAU445I sections 4.6.3.18 and 4.6.3.19.
#[test]
fn popm_w_clears_bits_19_to_16() {
    let m = run(msp430_asm!(
        cpu = "msp430x",
        "mov #0x0400, sp
         mova #0x11111, r12
         mova #0x22222, r13
         pushm.w #2, r13
         mova #0xfffff, r12
         popm.w #2, r13
         jmp ."
    ));
    assert_eq!((word(&m, 0x03FC), word(&m, 0x03FE)), (0x1111, 0x2222));
    let r = m.cpu.registers();
    assert_eq!((r.r[12], r.r[13], r.sp()), (0x01111, 0x02222, 0x0400));
}

/// PUSHM or POPM of SP faults, as PUSH of SP does: SLAU445I does not say
/// which SP each pushes or keeps.
#[test]
fn pushm_and_popm_of_sp_fault() {
    let pushm = msp430_asm!(cpu = "msp430x", "pushm #3, r2\n jmp .");
    let popm = msp430_asm!(cpu = "msp430x", "popm #3, r3\n jmp .");
    assert_eq!(what(pushm), "PUSHM of SP");
    assert_eq!(what(popm), "POPM of SP");
}

/// "RRUM.A #4,R5" divides R5 by 16, unsigned, and "RLAM.A #3,R5" multiplies
/// it by 8. SLAU445I sections 4.6.3.29 and 4.6.3.22.
#[test]
fn rrum_and_rlam_divide_and_multiply() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova #0x80000, r5
         rrum.a #4, r5
         mova #0x00101, r6
         rlam.a #3, r6
         jmp ."
    );
    let r = registers(elf).r;
    assert_eq!((r[5], r[6]), (0x08000, 0x00808));
}

/// C is the last bit shifted out: of RRAM.A #2 from 6h, bit 1. RRAM.W
/// clears bits 19 to 16 and keeps bit 15. SLAU445I sections 4.6.3.25.
#[test]
fn rram_carries_the_last_bit_out() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mova #0x00006, r5
         rram.a #2, r5
         mov sr, r12
         mova #0xf8000, r6
         rram.w #1, r6
         jmp ."
    );
    let r = registers(elf).r;
    assert_eq!((r[5], r[12] & u32::from(C)), (0x00001, u32::from(C)));
    assert_eq!(r[6], 0x0C000);
}

/// RRCM rotates through C, a bit at a time. SLAU445I section 4.6.3.27.
#[test]
fn rrcm_rotates_through_carry() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mov #0x0003, r5
         setc
         rrcm.w #2, r5
         jmp ."
    );
    assert_eq!(r(elf, 5), 0xC000);
}

/// RLAM leaves V undefined, SLAU445I section 4.6.3.22: a jump on it then
/// faults.
#[test]
fn rlam_leaves_v_undefined() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "mov #1, r5
         rlam #1, r5
         jge .+2
         jmp ."
    );
    assert_eq!(fault(elf), ComponentFault::Undefined { what: "V after DADD or RLAM" });
}

/// MOVA and CALLA have no constant generator: SR or R3 as their address
/// faults. SLAU445I does not say what one does.
#[test]
fn mova_from_sr_or_r3_as_an_address_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "; mova @r3, r5
         .word 0x0305
         jmp ."
    );
    assert_eq!(what(elf), "SR or R3 as the address of MOVA or CALLA");
}
