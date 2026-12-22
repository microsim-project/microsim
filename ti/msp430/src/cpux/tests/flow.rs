//! Jumps, calls, returns, reset and interrupts. SLAU445I sections 1.3,
//! 4.2, 4.3.1 and 4.5.1.3.

use microsim_asm::msp430_asm;

use super::{machine, r, registers, run, what, word};
use crate::bare::{Machine, Stepped, Stop};
use crate::cpu::Requests;
use crate::cpux::{Cpux, RESET_VECTOR};
use crate::flag::{GIE, SCG0};

/// A maskable request for vector `n`.
fn maskable(n: u32) -> Requests {
    Requests { maskable: 1 << n, nonmaskable: 0 }
}

/// The reset loads the PC from 0FFFEh, in 4 cycles, with SR 0. SLAU445I
/// table 4-8.
#[test]
fn reset_loads_the_pc_from_the_reset_vector_in_4_cycles() {
    let mut m = Machine::<Cpux>::extended();
    m.mem.poke(RESET_VECTOR, 0x34);
    m.mem.poke(RESET_VECTOR + 1, 0xC2);
    m.reset();
    assert_eq!(m.step(), Ok(Stepped::Cycles(4)));
    let r = m.cpu.registers();
    assert_eq!((r.pc(), r.sr()), (0xC234, 0));
}

/// A jump adds its offset to the PC's 20 bits. SLAU445I section 4.5.1.3.
#[test]
fn a_jump_adds_to_the_pc_s_20_bits() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "bra #up
         .section .upper, \"ax\"
         up: jmp next
         mov #1, r5
         next: jmp ."
    );
    let r = registers(elf);
    assert_eq!((r.pc(), r.r[5]), (0x10004, 0));
}

/// CALL pushes the PC's bits 15 to 0 only, and goes to a 16-bit address.
/// SLAU445I sections 4.3.1 and 4.6.2.9.
#[test]
fn call_pushes_16_bits_and_clears_pc_bits_19_to_16() {
    let m = run(msp430_asm!(
        cpu = "msp430x",
        "mov #0x0400, sp
         bra #up
         sub: jmp .
         .section .upper, \"ax\"
         up: call #sub"
    ));
    assert_eq!(m.cpu.registers().sp(), 0x03FE);
    assert_eq!(word(&m, 0x03FE), 0x0004);
    assert!(m.cpu.registers().pc() < 0x1_0000);
}

/// RET, MOV @SP+,PC, restores the PC's bits 15 to 0 and clears its bits 19
/// to 16, and MOV.W #value,PC clears them too. SLAU445I sections 4.3.1 and
/// 4.6.2.36.
#[test]
fn ret_and_mov_w_to_the_pc_clear_its_bits_19_to_16() {
    let ret = msp430_asm!(
        cpu = "msp430x",
        "mov #0x0400, sp
         bra #up
         done: jmp .
         .section .upper, \"ax\"
         up: push #done
         ret"
    );
    let mov = msp430_asm!(
        cpu = "msp430x",
        "mov #0x0400, sp
         bra #up
         done: jmp .
         .section .upper, \"ax\"
         up: mov #done, pc"
    );
    for elf in [ret, mov] {
        assert_eq!(registers(elf).pc(), 0xC008);
    }
}

/// CALLA pushes the PC's bits 19 to 16 and then its bits 15 to 0, and RETA
/// pops them back. SLAU445I sections 4.6.4.3 and 4.6.4.9, figure 4-4.
#[test]
fn calla_pushes_20_bits_and_reta_returns_to_them() {
    let mut m = machine(msp430_asm!(
        cpu = "msp430x",
        "mov #0x0400, sp
         bra #up
         sub: mov #1, r5
         reta
         .section .upper, \"ax\"
         up: calla #sub
         jmp ."
    ));
    for _ in 0..4 {
        m.step().unwrap();
    }
    assert_eq!(m.cpu.registers().sp(), 0x03FC);
    assert_eq!((word(&m, 0x03FC), word(&m, 0x03FE)), (0x0004, 0x0001));
    assert_eq!(m.run(100), Ok(Stop::Halted));
    let r = m.cpu.registers();
    assert_eq!((r.pc(), r.sp(), r.r[5]), (0x10004, 0x0400, 1));
}

/// CALLA EDE faults: SLAU445I counts the index from the address of the
/// index's word, gas from CALLA's, and GDB's simulator from the end of
/// CALLA.
#[test]
fn calla_ede_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "; calla EDE, with an index of 0
         .word 0x1390, 0x0000
         jmp ."
    );
    let want = "CALLA EDE, whose index SLAU445I, gas and GDB's simulator count from three places";
    assert_eq!(what(elf), want);
}

/// Vector n is at 0FF80h + 2n, and there are 63 below reset's: "The
/// interrupt vectors are in the address range 0FFFFh to 0FF80h, for a
/// maximum of 64 interrupt sources". SLAU445I section 1.3.6.
#[test]
fn vector_n_is_at_0ff80h_plus_2n() {
    let mut m = machine(msp430_asm!(
        cpu = "msp430x",
        "mov #0x0400, sp
         eint
         nop
         jmp .
         handler: jmp .
         .section .vectors, \"a\"
         .org 2 * 62
         .word handler"
    ));
    m.step().unwrap();
    m.step().unwrap();
    m.cpu.set_requests(maskable(62));
    // The NOP after EINT runs before the interrupt.
    m.step().unwrap();
    assert_eq!(m.step(), Ok(Stepped::Cycles(6)));
    assert_eq!(m.cpu.registers().pc(), 0xC00A);
    assert_eq!(word(&m, 0xFF80 + 2 * 62), 0xC00A);
}

/// An interrupt pushes the PC's bits 15 to 0, then SR with the PC's bits
/// 19 to 16 in its bits 15 to 12, clears SR but for SCG0, and takes 6
/// cycles. RETI restores the 20-bit PC, in 5. SLAU445I sections 1.3.4.1,
/// 1.3.4.2 and 4.2, figure 4-2, and table 4-8.
#[test]
fn an_interrupt_keeps_the_pc_s_bits_19_to_16_with_sr() {
    let mut m = machine(msp430_asm!(
        cpu = "msp430x",
        "mov #0x0400, sp
         bra #up
         handler: reti
         .section .upper, \"ax\"
         up: bis #0x48, sr
         nop
         nop
         jmp .
         .section .vectors, \"a\"
         .org 2 * 5
         .word handler"
    ));
    // The NOP after the BIS that sets GIE runs before the interrupt.
    for _ in 0..4 {
        m.step().unwrap();
    }
    m.cpu.set_requests(maskable(5));
    assert_eq!(m.step(), Ok(Stepped::Cycles(6)));
    m.cpu.set_requests(Requests::default());
    assert_eq!((word(&m, 0x03FE), word(&m, 0x03FC)), (0x0006, 0x1000 | GIE | SCG0));
    assert_eq!(m.cpu.registers().sr(), SCG0);
    assert_eq!(m.step(), Ok(Stepped::Cycles(5)));
    let r = m.cpu.registers();
    assert_eq!((r.pc(), r.sr(), r.sp()), (0x10006, GIE | SCG0, 0x0400));
}

/// "If the enable interrupt instruction (EINT) is immediately followed by
/// a disable interrupt instruction (DINT), a pending interrupt might not
/// be serviced. Further instructions after DINT might execute
/// incorrectly." SLAU445I section 1.3.4.1.
#[test]
fn clearing_gie_right_after_setting_it_faults() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "eint
         dint
         jmp ."
    );
    let want = "an instruction that clears GIE right after one that set it (SLAU445I section \
                1.3.4.1)";
    assert_eq!(what(elf), want);
}

/// With an instruction between them, EINT and DINT run.
#[test]
fn clearing_gie_an_instruction_later_runs() {
    let elf = msp430_asm!(
        cpu = "msp430x",
        "eint
         nop
         dint
         mov #1, r5
         jmp ."
    );
    assert_eq!(r(elf, 5), 1);
}

/// A fetch from where the bus has nothing causes a PUC, which the core
/// reports. SLAU445I section 1.2.
#[test]
fn a_fetch_from_nothing_resets() {
    let mut m = machine(msp430_asm!(cpu = "msp430x", "br #0x0100"));
    assert_eq!(m.run(10), Ok(Stop::FetchReset));
}
