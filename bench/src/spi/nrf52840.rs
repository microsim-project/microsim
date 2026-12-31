//! The nRF52840's SPI0 and SPIM0, at the same addresses.
//!
//! They are on P0.13 (SCK), P0.14 (MOSI) and P0.15 (MISO), and P0.16 is the
//! flash's /CS. SCK is 8 MHz.

use microsim_asm::thumb_asm;

use super::{Pins, read};
use crate::benchmark::Run;
use crate::boards;
use crate::memory::Buffer;

const PINS: Pins = Pins { cs: "P0.16", clk: "P0.13", di: "P0.14", r#do: "P0.15" };
const BUFFER: Buffer = Buffer { address: 0x2000_0400, size: 1024 };

/// SPI0, without DMA, whose READY the core polls.
pub fn spi() -> Run {
    read(boards::nrf52840(SPI), PINS, BUFFER)
}

/// SPIM0, which has the bytes from and to RAM by EasyDMA, with the core asleep.
pub fn spim() -> Run {
    read(boards::nrf52840(SPIM), PINS, BUFFER)
}

const SPI: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .p2align 2
        .word 0x20040000, reset
        .thumb_func
    reset:
        ldr r4, =0x50000500     @ P0
        movs r7, #1
        lsls r7, r7, #16
        str r7, [r4, #0x08]     @ OUTSET: P0.16
        str r7, [r4, #0x18]     @ DIRSET
        ldr r0, =0x50000734     @ PIN_CNF[13]: output, its input connected
        movs r1, #1
        str r1, [r0]
        movs r1, #3
        str r1, [r0, #4]        @ PIN_CNF[14]: output
        movs r1, #0
        str r1, [r0, #8]        @ PIN_CNF[15]: input
        ldr r3, =0x40003500     @ SPI0
        movs r1, #13
        str r1, [r3, #0x08]     @ PSEL.SCK
        movs r1, #14
        str r1, [r3, #0x0C]     @ PSEL.MOSI
        movs r1, #15
        str r1, [r3, #0x10]     @ PSEL.MISO
        ldr r1, =0x80000000
        str r1, [r3, #0x24]     @ FREQUENCY: 8 MHz
        movs r1, #1
        str r1, [r3]            @ ENABLE

        ldr r6, =0x40003108     @ EVENTS_READY
        str r7, [r4, #0x0C]     @ OUTCLR: P0.16
        movs r0, #0x03          @ Read Data, from address 0
        bl exchange
        movs r0, #0
        bl exchange
        movs r0, #0
        bl exchange
        movs r0, #0
        bl exchange

        ldr r5, =0x20000400
        ldr r8, =0x20000800
    1:  movs r0, #0
        bl exchange
        strb r0, [r5]
        adds r5, r5, #1
        cmp r5, r8
        bne 1b
        str r7, [r4, #0x08]     @ OUTSET: P0.16
        b .

    exchange:                   @ sends r0 and returns what came
        str r0, [r3, #0x1C]     @ TXD
    2:  ldr r1, [r6]
        cmp r1, #0
        beq 2b
        movs r1, #0
        str r1, [r6]
        ldr r0, [r3, #0x18]     @ RXD
        bx lr
    "
);

const SPIM: &[u8] = thumb_asm!(
    cpu = "cortex-m4",
    base = "0x0",
    "
        .p2align 2
        .word 0x20040000, reset
        .thumb_func
    reset:
        ldr r4, =0x50000500     @ P0
        movs r7, #1
        lsls r7, r7, #16
        str r7, [r4, #0x08]     @ OUTSET: P0.16
        str r7, [r4, #0x18]     @ DIRSET
        ldr r0, =0x50000734     @ PIN_CNF[13]: output, its input connected
        movs r1, #1
        str r1, [r0]
        movs r1, #3
        str r1, [r0, #4]        @ PIN_CNF[14]: output
        movs r1, #0
        str r1, [r0, #8]        @ PIN_CNF[15]: input
        ldr r3, =0x40003500     @ SPIM0
        movs r1, #13
        str r1, [r3, #0x08]     @ PSEL.SCK
        movs r1, #14
        str r1, [r3, #0x0C]     @ PSEL.MOSI
        movs r1, #15
        str r1, [r3, #0x10]     @ PSEL.MISO
        ldr r1, =0x80000000
        str r1, [r3, #0x24]     @ FREQUENCY: 8 MHz
        movs r1, #7
        str r1, [r3]            @ ENABLE

        ldr r0, =0x20000100     @ Read Data, from address 0
        movs r1, #0x03
        str r1, [r0]
        str r0, [r3, #0x44]     @ TXD.PTR
        movs r1, #4
        str r1, [r3, #0x48]     @ TXD.MAXCNT, after which it sends ORC, 0
        ldr r1, =0x200003FC     @ the answer to the command goes before the buffer
        str r1, [r3, #0x34]     @ RXD.PTR
        ldr r1, =1028
        str r1, [r3, #0x38]     @ RXD.MAXCNT
        cpsid i                 @ the interrupt wakes the core, and is not taken
        ldr r0, =0xE000E100     @ NVIC_ISER0: SPIM0, 3
        movs r1, #8
        str r1, [r0]
        ldr r0, =0x40003000
        movs r1, #0x40
        str r1, [r0, #0x304]    @ INTENSET: END
        str r7, [r4, #0x0C]     @ OUTCLR: P0.16
        movs r1, #1
        str r1, [r0, #0x10]     @ TASKS_START
        wfi
        str r7, [r4, #0x08]     @ OUTSET: P0.16
        b .
    "
);
