//! The nRF52840's SAADC, on P0.02, AIN0. Its own timer starts 100 000
//! conversions of 12 bits per second, and EasyDMA stores them while the core
//! sleeps.

use microsim_asm::thumb_asm;

use super::{SRAM, convert};
use crate::benchmark::Run;
use crate::boards;

pub fn saadc() -> Run {
    convert(boards::nrf52840(SAADC), "P0.02", SRAM, 1024)
}

const SAADC: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .p2align 2
        .word 0x20000200, reset
        .thumb_func
    reset:
        ldr r4, =0x40007500     @ SAADC, from ENABLE
        movs r1, #1
        str r1, [r4, #0x10]     @ CH[0].PSELP: AIN0
        movw r1, #0x1200
        str r1, [r4, #0x18]     @ CH[0].CONFIG: VDD / 4, a gain of 1/4, 3 us
        movs r1, #2
        str r1, [r4, #0xF0]     @ RESOLUTION: 12 bits
        movw r1, #0x10A0
        str r1, [r4, #0xF8]     @ SAMPLERATE: the timer, 16 MHz / 160
        ldr r1, =0x20000400
        str r1, [r4, #0x12C]    @ RESULT.PTR
        mov r1, #1024
        str r1, [r4, #0x130]    @ RESULT.MAXCNT
        movs r1, #1
        str r1, [r4]            @ ENABLE
        ldr r3, =0x40007000
        movs r1, #2
        str r1, [r3, #0x304]    @ INTENSET: END
        cpsid i                 @ the interrupt wakes the core, and is not taken
        ldr r0, =0xE000E100     @ NVIC_ISER: SAADC, 7
        movs r1, #0x80
        str r1, [r0]
        ldr r7, =0x200003FC
        movs r0, #0
        str r0, [r7]
    1:  ldr r0, [r7]
        cmp r0, #0
        beq 1b

        movs r1, #1
        str r1, [r3]            @ TASKS_START
    1:  ldr r0, [r3, #0x100]    @ EVENTS_STARTED
        cmp r0, #0
        beq 1b
        str r1, [r3, #0x04]     @ TASKS_SAMPLE
        wfi
        str r1, [r3, #0x08]     @ TASKS_STOP
        b .
    "
);
