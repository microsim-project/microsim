//! The STM32U545's SPI1, which has FIFOs.
//!
//! It is on PA5 (SCK), PA6 (MISO) and PA7 (MOSI), with AF5, and PA4 is the
//! flash's /CS. SCK is PCLK2 / 4, 1 MHz. CRCSIZE stays as it is after reset, as
//! ES0587 rev 6 section 2.18.1 has the last data corrupted with a smaller one.

use microsim_asm::thumb_asm;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::stm32u545::{Config, Standalone, device};

use super::{Pins, read};
use crate::benchmark::Run;
use crate::memory::Buffer;

const PINS: Pins = Pins { cs: "PA4", clk: "PA5", di: "PA7", r#do: "PA6" };
const BUFFER: Buffer = Buffer { address: 0x2000_0400, size: 1024 };

/// The core polls the SPI's status.
pub fn polled() -> Run {
    run(POLLED)
}

/// Two channels of GPDMA1, with the core asleep.
pub fn dma() -> Run {
    run(DMA)
}

fn run(elf: &[u8]) -> Run {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    read(mcu, PINS, BUFFER)
}

const POLLED: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .p2align 2
        .word 0x20000400, reset
        .thumb_func
    reset:
        ldr r0, =0x46020C80     @ RCC
        ldr r1, [r0, #0x0C]
        orr r1, r1, #1
        str r1, [r0, #0x0C]     @ AHB2ENR1: GPIOA
        ldr r1, =0x1000
        str r1, [r0, #0x24]     @ APB2ENR: SPI1
        ldr r4, =0x42020000     @ GPIOA
        movs r1, #0x10
        str r1, [r4, #0x18]     @ BSRR: PA4 high
        ldr r1, =0x55500000
        str r1, [r4, #0x20]     @ AFRL: PA5 to PA7 AF5
        ldr r1, =0xABFFA9FF
        str r1, [r4]            @ MODER: PA4 output, PA5 to PA7 alternate
        ldr r3, =0x40013000     @ SPI1
        ldr r1, =0x1000
        str r1, [r3]            @ CR1: SSI
        ldr r1, =0x10070007
        str r1, [r3, #0x08]     @ CFG1: PCLK2 / 4, CRCSIZE as after reset, 8 bits
        ldr r1, =0x84400000
        str r1, [r3, #0x0C]     @ CFG2: AFCNTR, SSM, MASTER
        ldr r1, =1028
        str r1, [r3, #0x04]     @ CR2: TSIZE, with the command
        ldr r1, =0x1001
        str r1, [r3]            @ CR1: SPE
        ldr r1, =0x1201
        str r1, [r3]            @ CR1: CSTART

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
        strb r0, [r3, #0x20]    @ TXDR
    2:  ldr r1, [r3, #0x14]     @ SR
        tst r1, #1              @ RXP
        beq 2b
        ldrb r0, [r3, #0x30]    @ RXDR
        bx lr
    "
);

const DMA: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .p2align 2
        .word 0x20000400, reset
        .thumb_func
    reset:
        ldr r0, =0x46020C80     @ RCC
        ldr r1, [r0, #0x08]
        orr r1, r1, #1
        str r1, [r0, #0x08]     @ AHB1ENR: GPDMA1
        ldr r1, [r0, #0x0C]
        orr r1, r1, #1
        str r1, [r0, #0x0C]     @ AHB2ENR1: GPIOA
        ldr r1, =0x1000
        str r1, [r0, #0x24]     @ APB2ENR: SPI1
        ldr r4, =0x42020000     @ GPIOA
        movs r1, #0x10
        str r1, [r4, #0x18]     @ BSRR: PA4 high
        ldr r1, =0x55500000
        str r1, [r4, #0x20]     @ AFRL: PA5 to PA7 AF5
        ldr r1, =0xABFFA9FF
        str r1, [r4]            @ MODER: PA4 output, PA5 to PA7 alternate
        ldr r3, =0x40013000     @ SPI1
        ldr r1, =0x1000
        str r1, [r3]            @ CR1: SSI
        ldr r1, =0x10070007
        str r1, [r3, #0x08]     @ CFG1: PCLK2 / 4, CRCSIZE as after reset, 8 bits
        ldr r1, =0x84400000
        str r1, [r3, #0x0C]     @ CFG2: AFCNTR, SSM, MASTER
        ldr r1, =4
        str r1, [r3, #0x04]     @ CR2: TSIZE, the command
        ldr r1, =0x1001
        str r1, [r3]            @ CR1: SPE
        ldr r1, =0x1201
        str r1, [r3]            @ CR1: CSTART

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

        ldr r1, =0x1000         @ the next transfer needs SPE clear and set
        str r1, [r3]            @ CR1: SSI
        movw r1, #0x3FFF
        str r1, [r3, #0x18]     @ IFCR
        ldr r1, =0x1007C007
        str r1, [r3, #0x08]     @ CFG1: and TXDMAEN, RXDMAEN
        ldr r1, =1024
        str r1, [r3, #0x04]     @ CR2: TSIZE

        ldr r5, =0x40020050     @ GPDMA1's channel 0
        str r1, [r5, #0x48]     @ C0BR1
        str r1, [r5, #0xC8]     @ C1BR1
        ldr r1, =0x00080000
        str r1, [r5, #0x40]     @ C0TR1: DINC, bytes
        movs r1, #6
        str r1, [r5, #0x44]     @ C0TR2: spi1_rx_dma
        ldr r1, =0x40013030
        str r1, [r5, #0x4C]     @ C0SAR: SPI1_RXDR
        ldr r1, =0x20000400
        str r1, [r5, #0x50]     @ C0DAR
        movs r1, #0
        str r1, [r5, #0xC0]     @ C1TR1: bytes
        movw r1, #0x407
        str r1, [r5, #0xC4]     @ C1TR2: spi1_tx_dma, the destination asks
        ldr r1, =zero
        str r1, [r5, #0xCC]     @ C1SAR
        ldr r1, =0x40013020
        str r1, [r5, #0xD0]     @ C1DAR: SPI1_TXDR
        cpsid i                 @ the interrupt wakes the core, and is not taken
        ldr r0, =0xE000E100     @ NVIC_ISER0: GPDMA1's channel 0, 29
        ldr r1, =0x20000000
        str r1, [r0]
        movw r1, #0x101
        str r1, [r5, #0x14]     @ C0CR: TCIE, EN
        movs r1, #1
        str r1, [r5, #0x94]     @ C1CR: EN
        ldr r1, =0x1001
        str r1, [r3]            @ CR1: SPE
        ldr r1, =0x1201
        str r1, [r3]            @ CR1: CSTART
        wfi
        movs r1, #0x10
        str r1, [r4, #0x18]     @ BSRR: PA4 high
        b .

    exchange:                   @ sends r0 and returns what came
        strb r0, [r3, #0x20]    @ TXDR
    2:  ldr r1, [r3, #0x14]     @ SR
        tst r1, #1              @ RXP
        beq 2b
        ldrb r0, [r3, #0x30]    @ RXDR
        bx lr

        .p2align 2
    zero:
        .word 0
    "
);
