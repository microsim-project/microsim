//! The STM32F411's ADC1, on PA1, channel 1. Its clock is PCLK2 / 2, 8 MHz.

use microsim_asm::thumb_asm;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::stm32f411::{Config, Standalone, device};

use super::{SRAM, convert};
use crate::benchmark::Run;

/// The core starts each conversion.
pub fn polled() -> Run {
    run(POLLED)
}

/// The ADC goes on by itself, and DMA2 takes the results.
pub fn dma() -> Run {
    run(DMA)
}

fn run(elf: &[u8]) -> Run {
    let config = Config::new(device()).skip_start_up();
    let mcu = Standalone::wired(config, |_, rails, chip| chip.pad("BOOT0", rails.gnd));
    let mut mcu = mcu.unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    convert(mcu, "PA1", SRAM, 1024)
}

const POLLED: &[u8] = thumb_asm!(
    "
        .p2align 2
        .word 0x20000200, reset
        .thumb_func
    reset:
        ldr r0, =0x40023800     @ RCC
        movs r1, #1
        str r1, [r0, #0x30]     @ AHB1ENR: GPIOA
        ldr r1, =0x100
        str r1, [r0, #0x44]     @ APB2ENR: ADC1
        ldr r0, =0x40020000     @ GPIOA
        ldr r1, [r0]
        movs r2, #0x0C
        orrs r1, r2
        str r1, [r0]            @ MODER: PA1 analog
        ldr r3, =0x40012000     @ ADC1
        movs r1, #1
        str r1, [r3, #0x34]     @ SQR3: channel 1
        str r1, [r3, #0x08]     @ CR2: ADON
        ldr r7, =0x200003FC
        movs r0, #0
        str r0, [r7]
    1:  ldr r0, [r7]
        cmp r0, #0
        beq 1b

        ldr r4, =0x40000001     @ SWSTART, ADON
        movs r2, #2             @ EOC
        ldr r5, =0x20000400
        ldr r6, =0x20000C00
    2:  str r4, [r3, #0x08]     @ CR2
    3:  ldr r0, [r3]            @ SR
        tst r0, r2
        beq 3b
        ldr r0, [r3, #0x4C]     @ DR
        strh r0, [r5]
        adds r5, #2
        cmp r5, r6
        bne 2b
        b .
    "
);

const DMA: &[u8] = thumb_asm!(
    "
        .p2align 2
        .word 0x20000200, reset
        .thumb_func
    reset:
        ldr r0, =0x40023800     @ RCC
        ldr r1, =0x400001
        str r1, [r0, #0x30]     @ AHB1ENR: GPIOA and DMA2
        ldr r1, =0x100
        str r1, [r0, #0x44]     @ APB2ENR: ADC1
        ldr r0, =0x40020000     @ GPIOA
        ldr r1, [r0]
        movs r2, #0x0C
        orrs r1, r2
        str r1, [r0]            @ MODER: PA1 analog
        ldr r3, =0x40012000     @ ADC1
        movs r1, #1
        str r1, [r3, #0x34]     @ SQR3: channel 1
        ldr r1, =0x103
        str r1, [r3, #0x08]     @ CR2: DMA, CONT, ADON
        ldr r5, =0x40026400     @ DMA2
        ldr r1, =1024
        str r1, [r5, #0x14]     @ S0NDTR
        ldr r1, =0x4001204C
        str r1, [r5, #0x18]     @ S0PAR: ADC1_DR
        ldr r1, =0x20000400
        str r1, [r5, #0x1C]     @ S0M0AR
        ldr r1, =0x2C11
        str r1, [r5, #0x10]     @ S0CR: channel 0, half-words, MINC, TCIE, EN
        cpsid i                 @ the interrupt wakes the core, and is not taken
        ldr r0, =0xE000E104     @ NVIC_ISER1: DMA2's stream 0, 56
        ldr r1, =0x1000000
        str r1, [r0]
        ldr r7, =0x200003FC
        movs r0, #0
        str r0, [r7]
    1:  ldr r0, [r7]
        cmp r0, #0
        beq 1b

        ldr r1, =0x40000103
        str r1, [r3, #0x08]     @ CR2: SWSTART
        wfi
        movs r1, #0
        str r1, [r3, #0x08]     @ CR2: off
        b .
    "
);
