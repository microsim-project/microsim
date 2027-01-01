//! The RP2350's SPI0, polled by the Cortex-M33.
//!
//! It is on GPIO0 (RX), GPIO2 (SCK) and GPIO3 (TX), and GPIO1 is the flash's
//! /CS. SCK is clk_peri / 4, from the ring oscillator at 11 MHz.

use super::{Pins, read};
use crate::benchmark::Run;
use crate::memory::Buffer;
use crate::rp2350::{arm, rp2350_asm};

const PINS: Pins = Pins { cs: "GPIO1", clk: "GPIO2", di: "GPIO3", r#do: "GPIO0" };
const BUFFER: Buffer = Buffer { address: 0x2000_1000, size: 1024 };

pub fn polled() -> Run {
    read(arm(POLLED), PINS, BUFFER)
}

const POLLED: &[u8] = rp2350_asm!(
    "
        ldr r0, =0x40023000     @ RESETS, clearing
        ldr r1, =0x40240        @ SPI0, IO_BANK0 and PADS_BANK0
        str r1, [r0]
        ldr r0, =0x40010000     @ CLOCKS
        mov r1, #0x800          @ ENABLE
        str r1, [r0, #0x48]     @ CLK_PERI_CTRL
        mov r4, #0xD0000000     @ the SIO
        movs r7, #2
        str r7, [r4, #0x18]     @ GPIO_OUT_SET: GPIO1
        str r7, [r4, #0x38]     @ GPIO_OE_SET
        ldr r0, =0x40028000     @ IO_BANK0
        movs r1, #1             @ an SPI
        str r1, [r0, #0x04]     @ GPIO0_CTRL: RX
        str r1, [r0, #0x14]     @ GPIO2_CTRL: SCK
        str r1, [r0, #0x1C]     @ GPIO3_CTRL: TX
        movs r1, #5             @ the SIO
        str r1, [r0, #0x0C]     @ GPIO1_CTRL
        ldr r3, =0x40080000     @ SPI0
        movs r1, #2
        str r1, [r3, #0x10]     @ SSPCPSR
        ldr r1, =0x107          @ SCR 1, 8 bits
        str r1, [r3]            @ SSPCR0
        movs r1, #2             @ SSE
        str r1, [r3, #0x04]     @ SSPCR1
        ldr r0, =0x40038000     @ PADS_BANK0
        movs r1, #0x56          @ not isolated
        str r1, [r0, #0x04]     @ GPIO0
        str r1, [r0, #0x08]     @ GPIO1
        str r1, [r0, #0x0C]     @ GPIO2
        str r1, [r0, #0x10]     @ GPIO3

        str r7, [r4, #0x20]     @ GPIO_OUT_CLR: GPIO1
        movs r0, #0x03          @ Read Data, from address 0
        bl exchange
        movs r0, #0
        bl exchange
        movs r0, #0
        bl exchange
        movs r0, #0
        bl exchange

        ldr r5, =0x20001000
        ldr r6, =0x20001400
    1:  movs r0, #0
        bl exchange
        strb r0, [r5], #1
        cmp r5, r6
        bne 1b
        str r7, [r4, #0x18]     @ GPIO_OUT_SET: GPIO1
        b .

    exchange:                   @ sends r0 and returns what came
        str r0, [r3, #0x08]     @ SSPDR
    2:  ldr r1, [r3, #0x0C]     @ SSPSR
        tst r1, #4              @ RNE
        beq 2b
        ldr r0, [r3, #0x08]     @ SSPDR
        bx lr
    "
);
