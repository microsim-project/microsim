//! The LPC55S69's Flexcomm 0 as an SPI.
//!
//! It is on PIO0_28 (SCK), PIO0_29 (MOSI), PIO0_30 (MISO) and PIO0_31 (SSEL0).
//! The FRO gives the CPU and the SPI 12 MHz, of which SCK is a quarter.

use super::{Pins, read};
use crate::benchmark::Run;
use crate::boards::{self, lpc55s69_asm};
use crate::memory::Buffer;

const PINS: Pins = Pins { cs: "PIO0_31", clk: "PIO0_28", di: "PIO0_29", r#do: "PIO0_30" };
const BUFFER: Buffer = Buffer { address: 0x2000_2000, size: 1024 };

/// CPU0 polls the SPI's status.
pub fn polled() -> Run {
    run(POLLED)
}

/// Two channels of the DMA, with the CPU asleep.
pub fn dma() -> Run {
    run(DMA)
}

fn run(elf: &[u8]) -> Run {
    read(boards::lpc55s69(elf), PINS, BUFFER)
}

const POLLED: &[u8] = lpc55s69_asm!(
    "
        .word 0x20008000, main
        .fill 62, 4, 0
        .thumb_func
    main:
        mov r0, #0x40000000     @ SYSCON
        mov r1, #0x2000
        str r1, [r0, #0x220]    @ AHBCLKCTRLSET0: IOCON
        mov r1, #0x800
        str r1, [r0, #0x224]    @ AHBCLKCTRLSET1: Flexcomm 0
        movs r1, #2
        str r1, [r0, #0x2B0]    @ FCCLKSEL0: the FRO of 12 MHz
        ldr r0, =0x40001000     @ IOCON
        ldr r1, =0x101          @ function 1, digital
        str r1, [r0, #0x70]     @ PIO0_28: SCK
        str r1, [r0, #0x74]     @ PIO0_29: MOSI
        str r1, [r0, #0x78]     @ PIO0_30: MISO
        str r1, [r0, #0x7C]     @ PIO0_31: SSEL0
        ldr r3, =0x40086000     @ Flexcomm 0
        movs r1, #2
        str r1, [r3, #0xFF8]    @ PSELID: an SPI
        movs r1, #3
        str r1, [r3, #0xE00]    @ FIFOCFG: both
        str r1, [r3, #0x424]    @ DIV: a quarter
        movs r1, #5
        str r1, [r3, #0x400]    @ CFG: a master, ENABLE

        ldr r0, =0x070E0003     @ 8 bits with SSEL0: Read Data, from address 0
        bl exchange
        ldr r4, =0x070E0000
        mov r0, r4
        bl exchange
        mov r0, r4
        bl exchange
        mov r0, r4
        bl exchange

        ldr r5, =0x20002000
        ldr r6, =0x200023FF
    1:  mov r0, r4
        bl exchange
        strb r0, [r5], #1
        cmp r5, r6
        blo 1b
        orr r4, r4, #0x100000   @ EOT, for the last
        beq 1b
        b .

    exchange:                   @ sends r0 and returns what came
        str r0, [r3, #0xE20]    @ FIFOWR
    2:  ldr r1, [r3, #0xE04]    @ FIFOSTAT
        tst r1, #0x40           @ RXNOTEMPTY
        beq 2b
        ldr r0, [r3, #0xE30]    @ FIFORD
        bx lr
    "
);

const DMA: &[u8] = lpc55s69_asm!(
    "
        .word 0x20008000, main
        .fill 62, 4, 0
        .thumb_func
    main:
        mov r0, #0x40000000     @ SYSCON
        ldr r1, =0x102000
        str r1, [r0, #0x220]    @ AHBCLKCTRLSET0: IOCON and DMA0
        mov r1, #0x800
        str r1, [r0, #0x224]    @ AHBCLKCTRLSET1: Flexcomm 0
        movs r1, #2
        str r1, [r0, #0x2B0]    @ FCCLKSEL0: the FRO of 12 MHz
        ldr r0, =0x40001000     @ IOCON
        ldr r1, =0x101          @ function 1, digital
        str r1, [r0, #0x70]     @ PIO0_28: SCK
        str r1, [r0, #0x74]     @ PIO0_29: MOSI
        str r1, [r0, #0x78]     @ PIO0_30: MISO
        str r1, [r0, #0x7C]     @ PIO0_31: SSEL0
        ldr r3, =0x40086000     @ Flexcomm 0
        movs r1, #2
        str r1, [r3, #0xFF8]    @ PSELID: an SPI
        movs r1, #3
        str r1, [r3, #0xE00]    @ FIFOCFG: both
        str r1, [r3, #0x424]    @ DIV: a quarter
        movs r1, #5
        str r1, [r3, #0x400]    @ CFG: a master, ENABLE

        ldr r0, =0x070E0003     @ 8 bits with SSEL0: Read Data, from address 0
        bl exchange
        ldr r4, =0x070E0000     @ the DMA's bytes keep the upper half
        mov r0, r4
        bl exchange
        mov r0, r4
        bl exchange
        mov r0, r4
        bl exchange

        ldr r5, =0x40082000     @ DMA0
        ldr r6, =0x20001000     @ the descriptors
        str r6, [r5, #0x08]     @ SRAMBASE
        movs r1, #1
        str r1, [r5]            @ CTRL
        movs r2, #0
        str r2, [r6]            @ holds the zero to send
        add r1, r3, #0xE30      @ channel 4, from FIFORD
        str r1, [r6, #0x44]
        ldr r1, =0x200023FF     @ to the last byte
        str r1, [r6, #0x48]
        str r2, [r6, #0x4C]
        str r6, [r6, #0x54]     @ channel 5, from the zero
        add r1, r3, #0xE20      @ to FIFOWR
        str r1, [r6, #0x58]
        str r2, [r6, #0x5C]
        movs r1, #1             @ PERIPHREQEN
        str r1, [r5, #0x440]    @ CFG4
        str r1, [r5, #0x450]    @ CFG5
        movs r1, #0x30
        str r1, [r5, #0x20]     @ ENABLESET0
        movs r1, #0x10
        str r1, [r5, #0x48]     @ INTENSET0: channel 4
        ldr r1, =0x03FF401D     @ 1024 bytes, DSTINC, SETINTA
        str r1, [r5, #0x448]    @ XFERCFG4
        ldr r1, =0x03FF000D     @ 1024 bytes
        str r1, [r5, #0x458]    @ XFERCFG5
        cpsid i                 @ the interrupt wakes the core, and is not taken
        ldr r0, =0xE000E100     @ NVIC_ISER0: DMA0, 1
        movs r1, #2
        str r1, [r0]
        ldr r1, =0x3003
        str r1, [r3, #0xE00]    @ FIFOCFG: DMATX, DMARX
        wfi
        ldr r0, =0x075E0000     @ EOT, and RXIGNORE
        str r0, [r3, #0xE20]    @ FIFOWR: a byte more, which ends the read
        b .

    exchange:                   @ sends r0 and returns what came
        str r0, [r3, #0xE20]    @ FIFOWR
    2:  ldr r1, [r3, #0xE04]    @ FIFOSTAT
        tst r1, #0x40           @ RXNOTEMPTY
        beq 2b
        ldr r0, [r3, #0xE30]    @ FIFORD
        bx lr
    "
);
