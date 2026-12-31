//! The RP2040's SPI0.
//!
//! It is on GPIO0 (RX), GPIO2 (SCK) and GPIO3 (TX), and GPIO1 is the flash's
//! /CS. SCK is clk_peri / 4, from the ROSC at 6.5 MHz. The programs are in the
//! boot ROM's place, so nothing runs from flash.

use microsim_asm::thumb_asm;
use microsim_core::param::Param;
use microsim_rp::rp2040::{Config, Standalone, device};

use super::{Pins, read};
use crate::benchmark::Run;
use crate::memory::Buffer;
use crate::rp2040::rom;

const PINS: Pins = Pins { cs: "GPIO1", clk: "GPIO2", di: "GPIO3", r#do: "GPIO0" };
const BUFFER: Buffer = Buffer { address: 0x2000_0400, size: 1024 };

/// Core 0 polls the SPI's status.
pub fn polled() -> Run {
    run(POLLED)
}

/// Two channels of the DMA, with the cores asleep.
pub fn dma() -> Run {
    run(DMA)
}

fn run(elf: &[u8]) -> Run {
    let config = Config::new(device(), &rom(elf)).params(Param::Typical);
    read(Standalone::new(config).unwrap(), PINS, BUFFER)
}

const POLLED: &[u8] = thumb_asm!(
    "
        ldr r0, =0x4000F000     @ RESETS, clearing
        ldr r1, =0x10120        @ SPI0, IO_BANK0 and PADS_BANK0
        str r1, [r0]
        ldr r0, =0x40008000     @ CLOCKS
        ldr r1, =0x800          @ ENABLE
        str r1, [r0, #0x48]     @ CLK_PERI_CTRL
        ldr r4, =0xD0000000     @ the SIO
        movs r7, #2
        str r7, [r4, #0x14]     @ GPIO_OUT_SET: GPIO1
        str r7, [r4, #0x24]     @ GPIO_OE_SET
        ldr r0, =0x40014000     @ IO_BANK0
        movs r1, #1             @ an SPI
        str r1, [r0, #0x04]     @ GPIO0_CTRL: RX
        str r1, [r0, #0x14]     @ GPIO2_CTRL: SCK
        str r1, [r0, #0x1C]     @ GPIO3_CTRL: TX
        movs r1, #5             @ the SIO
        str r1, [r0, #0x0C]     @ GPIO1_CTRL
        ldr r3, =0x4003C000     @ SPI0
        movs r1, #2
        str r1, [r3, #0x10]     @ SSPCPSR
        ldr r1, =0x107          @ SCR 1, 8 bits
        str r1, [r3]            @ SSPCR0
        movs r1, #2             @ SSE
        str r1, [r3, #0x04]     @ SSPCR1

        str r7, [r4, #0x18]     @ GPIO_OUT_CLR: GPIO1
        movs r0, #0x03          @ Read Data, from address 0
        bl exchange
        movs r0, #0
        bl exchange
        movs r0, #0
        bl exchange
        movs r0, #0
        bl exchange

        ldr r5, =0x20000400
        ldr r6, =0x20000800
    1:  movs r0, #0
        bl exchange
        strb r0, [r5]
        adds r5, r5, #1
        cmp r5, r6
        bne 1b
        str r7, [r4, #0x14]     @ GPIO_OUT_SET: GPIO1
        b .

    exchange:                   @ sends r0 and returns what came
        str r0, [r3, #0x08]     @ SSPDR
        movs r2, #4             @ RNE
    2:  ldr r1, [r3, #0x0C]     @ SSPSR
        tst r1, r2
        beq 2b
        ldr r0, [r3, #0x08]     @ SSPDR
        bx lr
    "
);

const DMA: &[u8] = thumb_asm!(
    "
        ldr r0, =0x4000F000     @ RESETS, clearing
        ldr r1, =0x10124        @ SPI0, IO_BANK0, PADS_BANK0 and DMA
        str r1, [r0]
        ldr r0, =0x40008000     @ CLOCKS
        ldr r1, =0x800          @ ENABLE
        str r1, [r0, #0x48]     @ CLK_PERI_CTRL
        ldr r4, =0xD0000000     @ the SIO
        movs r7, #2
        str r7, [r4, #0x14]     @ GPIO_OUT_SET: GPIO1
        str r7, [r4, #0x24]     @ GPIO_OE_SET
        ldr r0, =0x40014000     @ IO_BANK0
        movs r1, #1             @ an SPI
        str r1, [r0, #0x04]     @ GPIO0_CTRL: RX
        str r1, [r0, #0x14]     @ GPIO2_CTRL: SCK
        str r1, [r0, #0x1C]     @ GPIO3_CTRL: TX
        movs r1, #5             @ the SIO
        str r1, [r0, #0x0C]     @ GPIO1_CTRL
        ldr r3, =0x4003C000     @ SPI0
        movs r1, #2
        str r1, [r3, #0x10]     @ SSPCPSR
        ldr r1, =0x107          @ SCR 1, 8 bits
        str r1, [r3]            @ SSPCR0
        movs r1, #2             @ SSE
        str r1, [r3, #0x04]     @ SSPCR1

        str r7, [r4, #0x18]     @ GPIO_OUT_CLR: GPIO1
        movs r0, #0x03          @ Read Data, from address 0
        bl exchange
        movs r0, #0
        bl exchange
        movs r0, #0
        bl exchange
        movs r0, #0
        bl exchange

        movs r1, #3
        str r1, [r3, #0x24]     @ SSPDMACR: TXDMAE, RXDMAE
        ldr r5, =0x50000000     @ the DMA, channel 0
        ldr r2, =0x4003C008     @ SSPDR
        ldr r1, =0x20000000     @ holds the zero to send
        movs r0, #0
        str r0, [r1]
        str r1, [r5, #0x40]     @ CH1_READ_ADDR
        str r2, [r5, #0x44]     @ CH1_WRITE_ADDR
        str r2, [r5, #0x00]     @ CH0_READ_ADDR
        ldr r1, =0x20000400
        str r1, [r5, #0x04]     @ CH0_WRITE_ADDR
        ldr r1, =1024
        str r1, [r5, #0x08]     @ CH0_TRANS_COUNT
        str r1, [r5, #0x48]     @ CH1_TRANS_COUNT
        cpsid i                 @ the interrupt wakes the core, and is not taken
        ldr r0, =0xE000E100     @ NVIC_ISER: DMA_IRQ_0, 11
        ldr r1, =0x800
        str r1, [r0]
        ldr r0, =0x50000404     @ INTE0: channel 0
        movs r1, #1
        str r1, [r0]
        ldr r1, =0x88021        @ SPI0_RX, INCR_WRITE, bytes, EN
        str r1, [r5, #0x0C]     @ CH0_CTRL_TRIG
        ldr r1, =0x80801        @ SPI0_TX, chained to itself, bytes, EN
        str r1, [r5, #0x4C]     @ CH1_CTRL_TRIG
        wfi
        str r7, [r4, #0x14]     @ GPIO_OUT_SET: GPIO1
        b .

    exchange:                   @ sends r0 and returns what came
        str r0, [r3, #0x08]     @ SSPDR
        movs r2, #4             @ RNE
    2:  ldr r1, [r3, #0x0C]     @ SSPSR
        tst r1, r2
        beq 2b
        ldr r0, [r3, #0x08]     @ SSPDR
        bx lr
    "
);
