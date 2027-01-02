//! The STM32F411's SPI1, of the older kind, without a FIFO.
//!
//! It is on PA5 (SCK), PA6 (MISO) and PA7 (MOSI), with AF5, and PA4 is the
//! flash's /CS. SCK is PCLK2 / 4, 4 MHz.

use microsim_asm::thumb_asm;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::stm32f411::{Config, Standalone, device};

use super::{Pins, read};
use crate::benchmark::Run;
use crate::memory::Buffer;

const PINS: Pins = Pins { cs: "PA4", clk: "PA5", di: "PA7", r#do: "PA6" };
const BUFFER: Buffer = Buffer { address: 0x2000_0400, size: 1024 };

/// The core polls the SPI's status.
pub fn polled() -> Run {
    run(POLLED)
}

/// Two streams of DMA2, with the core asleep.
pub fn dma() -> Run {
    run(DMA)
}

fn run(elf: &[u8]) -> Run {
    let config = Config::new(device()).skip_start_up();
    let mcu = Standalone::wired(config, |_, rails, chip| chip.pad("BOOT0", rails.gnd));
    let mut mcu = mcu.unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    read(mcu, PINS, BUFFER)
}

const POLLED: &[u8] = thumb_asm!(
    "
        .p2align 2
        .word 0x20000400, reset
        .thumb_func
    reset:
        ldr r0, =0x40023800     @ RCC
        ldr r1, =0x1
        str r1, [r0, #0x30]     @ AHB1ENR: GPIOA
        ldr r1, =0x1000
        str r1, [r0, #0x44]     @ APB2ENR: SPI1EN
        ldr r4, =0x40020000     @ GPIOA
        movs r1, #0x10
        str r1, [r4, #0x18]     @ BSRR: PA4 high
        ldr r1, =0x55500000
        str r1, [r4, #0x20]     @ AFRL: PA5 to PA7 AF5
        ldr r1, [r4]            @ MODER: PA4 output, PA5 to PA7 alternate
        ldr r2, =0xA900
        orrs r1, r2
        str r1, [r4]
        ldr r3, =0x40013000     @ SPI1
        ldr r1, =0x034C         @ CR1: SSM, SSI, SPE, PCLK2 / 4, MSTR
        str r1, [r3]

        ldr r1, =0x00100000
        str r1, [r4, #0x18]     @ BSRR: PA4 low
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
        movs r1, #0x10
        str r1, [r4, #0x18]     @ BSRR: PA4 high
        b .

    exchange:                   @ sends r0 and returns what came
        strb r0, [r3, #0xC]     @ DR
        movs r2, #1             @ RXNE
    2:  ldr r1, [r3, #8]        @ SR
        tst r1, r2
        beq 2b
        ldrb r0, [r3, #0xC]
        bx lr
    "
);

const DMA: &[u8] = thumb_asm!(
    "
        .p2align 2
        .word 0x20000400, reset
        .thumb_func
    reset:
        ldr r0, =0x40023800     @ RCC
        ldr r1, =0x400001
        str r1, [r0, #0x30]     @ AHB1ENR: GPIOA and DMA2
        ldr r1, =0x1000
        str r1, [r0, #0x44]     @ APB2ENR: SPI1EN
        ldr r4, =0x40020000     @ GPIOA
        movs r1, #0x10
        str r1, [r4, #0x18]     @ BSRR: PA4 high
        ldr r1, =0x55500000
        str r1, [r4, #0x20]     @ AFRL: PA5 to PA7 AF5
        ldr r1, [r4]            @ MODER: PA4 output, PA5 to PA7 alternate
        ldr r2, =0xA900
        orrs r1, r2
        str r1, [r4]
        ldr r3, =0x40013000     @ SPI1
        ldr r1, =0x034C         @ CR1: SSM, SSI, SPE, PCLK2 / 4, MSTR
        str r1, [r3]

        ldr r1, =0x00100000
        str r1, [r4, #0x18]     @ BSRR: PA4 low
        movs r0, #0x03          @ Read Data, from address 0
        bl exchange
        movs r0, #0
        bl exchange
        movs r0, #0
        bl exchange
        movs r0, #0
        bl exchange

        ldr r5, =0x40026400     @ DMA2
        ldr r2, =0x4001300C     @ SPI1_DR
        ldr r1, =1024
        str r1, [r5, #0x14]     @ S0NDTR
        str r1, [r5, #0x5C]     @ S3NDTR
        str r2, [r5, #0x18]     @ S0PAR
        str r2, [r5, #0x60]     @ S3PAR
        ldr r1, =0x20000400
        str r1, [r5, #0x1C]     @ S0M0AR
        ldr r1, =zero
        str r1, [r5, #0x64]     @ S3M0AR
        cpsid i                 @ the interrupt wakes the core, and is not taken
        ldr r0, =0xE000E104     @ NVIC_ISER1: DMA2's stream 0, 56
        ldr r1, =0x1000000
        str r1, [r0]
        ldr r1, =0x06000411
        str r1, [r5, #0x10]     @ S0CR: channel 3, SPI1_RX, MINC, TCIE, EN
        ldr r1, =0x06000041
        str r1, [r5, #0x58]     @ S3CR: channel 3, SPI1_TX, to it, EN
        movs r1, #3
        str r1, [r3, #4]        @ CR2: TXDMAEN, RXDMAEN
        wfi
        movs r1, #0x10
        str r1, [r4, #0x18]     @ BSRR: PA4 high
        b .

    exchange:                   @ sends r0 and returns what came
        strb r0, [r3, #0xC]     @ DR
        movs r2, #1             @ RXNE
    2:  ldr r1, [r3, #8]        @ SR
        tst r1, r2
        beq 2b
        ldrb r0, [r3, #0xC]
        bx lr

        .p2align 2
    zero:
        .word 0
    "
);
