//! The nRF52840's TWI0 and TWIM0, at the same addresses.
//!
//! They are on P0.27 (SCL) and P0.26 (SDA), at 250 kbps.

use microsim_asm::thumb_asm;

use super::{Pins, read};
use crate::benchmark::Run;
use crate::boards;
use crate::memory::Buffer;

const PINS: Pins = Pins { scl: "P0.27", sda: "P0.26" };
const BUFFER: Buffer = Buffer { address: 0x2000_0400, size: 1024 };

/// TWI0, without DMA, whose events the core polls.
pub fn twi() -> Run {
    read(boards::nrf52840(TWI), PINS, BUFFER)
}

/// TWIM0, which has the bytes from and to RAM by EasyDMA, with the core asleep.
pub fn twim() -> Run {
    read(boards::nrf52840(TWIM), PINS, BUFFER)
}

const TWI: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .p2align 2
        .word 0x20040000, reset
        .thumb_func
    reset:
        ldr r0, =0x50000768     @ PIN_CNF[26] and PIN_CNF[27]: inputs, S0D1
        movw r1, #0x600
        str r1, [r0]
        str r1, [r0, #4]
        ldr r3, =0x40003000     @ TWI0
        movs r1, #27
        str r1, [r3, #0x508]    @ PSEL.SCL
        movs r1, #26
        str r1, [r3, #0x50C]    @ PSEL.SDA
        ldr r1, =0x04000000
        str r1, [r3, #0x524]    @ FREQUENCY: 250 kbps
        movs r1, #0x50
        str r1, [r3, #0x588]    @ ADDRESS
        movs r1, #5
        str r1, [r3, #0x500]    @ ENABLE

        movs r1, #1
        str r1, [r3, #0x08]     @ TASKS_STARTTX
        bl send                 @ address 0
        bl send
        movs r1, #1
        str r1, [r3, #0x200]    @ SHORTS: BB_SUSPEND
        str r1, [r3, #0x00]     @ TASKS_STARTRX
        ldr r5, =0x20000400
        ldr r6, =0x200007FF
    1:  ldr r0, [r3, #0x108]    @ EVENTS_RXDREADY
        cmp r0, #0
        beq 1b
        movs r0, #0
        str r0, [r3, #0x108]
        cmp r5, r6
        beq 3f
        adds r0, r5, #1
        cmp r0, r6
        bne 2f
        movs r1, #2             @ before the last: SHORTS: BB_STOP
        str r1, [r3, #0x200]
    2:  ldr r0, [r3, #0x518]    @ RXD
        strb r0, [r5], #1
        movs r1, #1
        str r1, [r3, #0x20]     @ TASKS_RESUME
        b 1b
    3:  ldr r0, [r3, #0x518]
        strb r0, [r5]
        b .

    send:                       @ sends a 0
        movs r0, #0
        str r0, [r3, #0x51C]    @ TXD
    4:  ldr r0, [r3, #0x11C]    @ EVENTS_TXDSENT
        cmp r0, #0
        beq 4b
        movs r0, #0
        str r0, [r3, #0x11C]
        bx lr
    "
);

const TWIM: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .p2align 2
        .word 0x20040000, reset
        .thumb_func
    reset:
        ldr r0, =0x50000768     @ PIN_CNF[26] and PIN_CNF[27]: inputs, S0D1
        movw r1, #0x600
        str r1, [r0]
        str r1, [r0, #4]
        ldr r3, =0x40003000     @ TWIM0
        movs r1, #27
        str r1, [r3, #0x508]    @ PSEL.SCL
        movs r1, #26
        str r1, [r3, #0x50C]    @ PSEL.SDA
        ldr r1, =0x04000000
        str r1, [r3, #0x524]    @ FREQUENCY: 250 kbps
        movs r1, #0x50
        str r1, [r3, #0x588]    @ ADDRESS
        movs r1, #6
        str r1, [r3, #0x500]    @ ENABLE

        ldr r0, =0x20000100     @ address 0
        movs r1, #0
        str r1, [r0]
        str r0, [r3, #0x544]    @ TXD.PTR
        movs r1, #2
        str r1, [r3, #0x548]    @ TXD.MAXCNT
        ldr r1, =0x20000400
        str r1, [r3, #0x534]    @ RXD.PTR
        mov r1, #1024
        str r1, [r3, #0x538]    @ RXD.MAXCNT
        movw r1, #0x1080
        str r1, [r3, #0x200]    @ SHORTS: LASTTX_STARTRX, LASTRX_STOP
        cpsid i                 @ the interrupt wakes the core, and is not taken
        ldr r0, =0xE000E100     @ NVIC_ISER0: TWIM0, 3
        movs r1, #8
        str r1, [r0]
        movs r1, #2
        str r1, [r3, #0x304]    @ INTENSET: STOPPED
        movs r1, #1
        str r1, [r3, #0x08]     @ TASKS_STARTTX
        wfi
        b .
    "
);
