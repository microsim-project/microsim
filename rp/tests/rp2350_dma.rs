//! The RP2350's DMA as its processors use it. What a channel does has tests of
//! its own in `src/dma/tests.rs`.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8, if no other document is named.

use microsim_arm::Size::Word;
use microsim_asm::thumb_asm;

use crate::rp2350_arm::{PRECISE, r, run};

/// Section 12.6.5: "The RP2350 DMA provides four system IRQs". Table 95:
/// DMA_IRQ_3 is interrupt 13. The handler acknowledges the channel at INTS3,
/// and the interrupt does not come again.
#[test]
fn a_program_copies_with_the_dma_and_gets_its_fourth_interrupt() {
    let mut mcu = run(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x20000000",
        "
        ldr r0, =0x40023000
        movs r1, #1 << 2
        str r1, [r0]
        ldr r0, =0xE000ED08
        ldr r1, =vectors
        str r1, [r0]
        ldr r0, =0xE000E100
        ldr r1, =1 << 13
        str r1, [r0]
        movs r7, #0
        ldr r0, =0x50000000
        ldr r1, =data
        str r1, [r0]
        ldr r1, =0x20001000
        str r1, [r0, #4]
        movs r1, #3
        str r1, [r0, #8]
        ldr r2, =0x50000434
        movs r1, #1
        str r1, [r2]
        ldr r1, =0x007E0059
        str r1, [r0, #0xC]
    1:  wfi
        cmp r7, #0
        beq 1b
        nop
        nop
        b .
        .p2align 2
    data:
        .word 11, 22, 33
        .p2align 9
    vectors:
        .word 0x20008000, 0
        .rept 27
        .word 0
        .endr
        .word handler + 1
        .thumb_func
    handler:
        adds r7, #1
        ldr r3, =0x5000043C
        ldr r4, [r3]
        str r4, [r3]
        dsb
        bx lr
        "
    ));
    assert_eq!((r(&mcu)[7], r(&mcu)[4]), (1, 1));
    let copied = [0, 4, 8].map(|at| mcu.read(0x2000_1000 + at, Word).unwrap());
    assert_eq!(copied, [11, 22, 33]);
}

/// Section 12.6.6.1: "At reset, all channels are assigned to the SP security
/// level", and "access from a lower level returns a bus fault". INTR shows a
/// channel's interrupt as 0 then (table 1272), and N_CHANNELS has no level.
///
/// ACCESSCTRL lets unprivileged Secure code through to the DMA (table 962).
#[test]
fn unprivileged_code_gets_a_bus_error_at_a_channel() {
    let mcu = run(thumb_asm!(
        cpu = "cortex-m33",
        base = "0x20000000",
        "
        ldr r0, =0x40023000
        movs r1, #1 << 2
        str r1, [r0]
        ldr r0, =0xE000ED08
        ldr r1, =vectors
        str r1, [r0]
        movs r1, #0
        ldr r0, =0x50000000
        str r1, [r0, #0x1C]
        movs r7, #1
        msr CONTROL, r7
        isb
        ldr r0, =0x50000468
        ldr r5, [r0]
        ldr r0, =0x50000400
        ldr r6, [r0]
        movs r7, #2
        ldr r0, =0x50000008
        ldr r1, [r0]
        movs r7, #3
        b .
        .p2align 9
    vectors:
        .word 0x20008000, 0, 0, fault + 1
        .thumb_func
    fault:
        ldr r0, =0xE000ED28
        ldr r1, [r0]
        ldr r2, [r0, #0x10]
        b .
        "
    ));
    assert_eq!(r(&mcu)[5..8], [16, 0, 2]);
    assert_eq!(r(&mcu)[1..3], [PRECISE, 0x5000_0008]);
}
