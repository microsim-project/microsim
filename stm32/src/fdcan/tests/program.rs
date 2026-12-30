//! A program that answers frames from the interrupt of FDCAN1.

use microsim_asm::thumb_asm;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;

/// Set FDCAN1 up as the registers of RM0456 rev 7 chapter 70 want it, sleep,
/// and answer each frame in Rx FIFO 0 with one whose identifier is 1 higher and
/// whose first word of data is inverted.
///
/// The test has put the pins and the clocks as [`bench`] does.
const FIRMWARE: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .word 0x20001000, main
        .org 0xDC
        .word handler       @ 39: FDCAN1_IT0
        .thumb_func
    main:
        ldr r7, =0x20000800 @ the test sets it once the clocks run
    1:
        ldr r0, [r7]
        cmp r0, #0
        beq 1b
        ldr r4, =0x4000A400
        ldr r5, =0x4000AC00
        movs r0, #0
        movs r1, #212
    2:
        str r0, [r5], #4
        subs r1, #1
        bne 2b
        movs r0, #1
        str r0, [r4, #0x18] @ CCCR: INIT
    3:
        ldr r1, [r4, #0x18]
        tst r1, #1
        beq 3b
        movs r0, #3
        str r0, [r4, #0x18] @ CCCR: INIT and CCE
        ldr r0, =0x02000401
        str r0, [r4, #0x1C] @ NBTP
        movs r0, #1
        str r0, [r4, #0x54] @ IE: RF0NE
        str r0, [r4, #0x5C] @ ILE: EINT0
        ldr r1, =0xE000E104 @ NVIC_ISER1
        movs r0, #0x80
        str r0, [r1]
        movs r0, #0
        str r0, [r4, #0x18] @ CCCR
    4:
        wfi
        b 4b

        .thumb_func
    handler:
        movs r0, #1
        str r0, [r4, #0x50] @ IR: RF0N
        ldr r0, [r4, #0x90] @ RXF0S
        ubfx r0, r0, #8, #2 @ F0GI
        movs r1, #72
        mul r2, r0, r1
        ldr r3, =0x4000ACB0
        add r2, r3
        ldr r3, [r4, #0xC4] @ TXFQS
        ubfx r3, r3, #16, #2 @ TFQPI
        mul r1, r3, r1
        ldr r6, =0x4000AE78
        add r1, r6
        ldr r6, [r2]
        add r6, #0x40000
        str r6, [r1]
        ldr r6, [r2, #4]
        and r6, #0xF0000
        str r6, [r1, #4]
        ldr r6, [r2, #8]
        mvns r6, r6
        str r6, [r1, #8]
        ldr r6, [r2, #12]
        str r6, [r1, #12]
        str r0, [r4, #0x94] @ RXF0A
        movs r0, #1
        lsls r0, r3
        str r0, [r4, #0xCC] @ TXBAR
        bx lr
    "
);

/// The interrupt wakes the core for each frame.
#[test]
fn firmware_answers_frames_from_the_interrupt() {
    let mut b = unclocked();
    b.mcu.load(&elf_parse(FIRMWARE, EM_ARM).unwrap()).unwrap();
    b.poke(RCC + APB1ENR2, FDCAN1EN).poke(0x2000_0800, 1);
    b.pass(2000);
    let data = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88];
    (0..5).for_each(|n| _ = b.send(std(0x100 + 2 * n, &data)));
    b.pass(4000);
    let answer = [0xEE, 0xDD, 0xCC, 0xBB, 0x55, 0x66, 0x77, 0x88];
    let answers: Vec<_> = (0..5).map(|n| std(0x101 + 2 * n, &answer)).collect();
    assert_eq!(b.received(), answers);
}
