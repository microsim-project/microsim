//! The firmware of the Stop mode tests, which the chips share.

use microsim_asm::thumb_asm;

/// What the firmware reads from the SRAM: whether to go into deep sleep, and
/// the interrupts to enable before.
pub(super) const GO: u32 = 0x2000_0000;
pub(super) const ISER: u32 = 0x2000_0004;

/// Deep sleep with WFI each time the test sets [`GO`].
pub(super) const FIRMWARE: &[u8] = thumb_asm!(
    "
        .word 0x20001000, main
        .thumb_func
    main:
        cpsid i
        ldr r0, =0x20000000
        ldr r1, =0xE000E100   @ NVIC_ISER
        ldr r2, =0xE000ED10   @ SCR
        ldr r3, =0x50000018   @ GPIOA_BSRR
        movs r4, #0x20        @ PA5
        lsls r5, r4, #16
        movs r6, #4           @ SLEEPDEEP
        str r6, [r2]
    wait:
        ldr r6, [r0]
        cmp r6, #0
        beq wait
        movs r6, #0
        str r6, [r0]
        ldr r6, [r0, #4]
        str r6, [r1]
        str r4, [r3]
        wfi
        str r5, [r3]
        b wait
    "
);

/// FIRMWARE's `movs r6, #4`, which sets SLEEPDEEP, and the same with 0, which
/// leaves it clear.
pub(super) const DEEP: (u16, u16) = (0x2604, 0x2600);
