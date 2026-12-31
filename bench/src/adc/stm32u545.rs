//! The STM32U545's ADC1, with 14 bits, and ADC4, with 12, both on PC0, their
//! channel 1. HCLK, the HSI16, clocks them.

use microsim_asm::thumb_asm;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::stm32u545::{Config, Standalone, device};

use super::{SRAM, convert};
use crate::benchmark::Run;

pub fn adc1() -> Run {
    run(ADC1, 4096)
}

pub fn adc4() -> Run {
    run(ADC4, 1024)
}

fn run(elf: &[u8], code: u32) -> Run {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    convert(mcu, "PC0", SRAM, code)
}

const ADC1: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .p2align 2
        .word 0x20000200, reset
        .thumb_func
    reset:
        ldr r0, =0x40022000     @ FLASH_ACR: a wait state
        movs r1, #1
        str r1, [r0]
    1:  ldr r2, [r0]
        cmp r2, r1
        bne 1b
        ldr r0, =0x46020C00     @ RCC
        ldr r1, [r0]
        orr r1, r1, #0x100
        str r1, [r0]            @ CR: HSION
    1:  ldr r1, [r0]
        tst r1, #0x400          @ HSIRDY
        beq 1b
        movs r1, #1
        str r1, [r0, #0x1C]     @ CFGR1: the HSI16
        ldr r1, [r0, #0x94]
        orr r1, r1, #0x04
        str r1, [r0, #0x94]     @ AHB3ENR: PWR
        ldr r1, [r0, #0xA8]
        orr r1, r1, #0x02
        str r1, [r0, #0xA8]     @ APB3ENR: SYSCFG
        ldr r1, [r0, #0x8C]
        orr r1, r1, #0x400
        str r1, [r0, #0x8C]     @ AHB2ENR1: ADC1
        ldr r1, [r0, #0x8C]
        ldr r2, =0x46020810     @ PWR_SVMCR: ASV
        mov r1, #0x40000000
        str r1, [r2]
        ldr r2, =0x46000404     @ SYSCFG_CFGR1: ANASWVDD
        mov r1, #0x200
        str r1, [r2]

        ldr r3, =0x42028000     @ ADC1
        movs r1, #0
        str r1, [r3, #0x08]     @ CR: out of deep power-down
        mov r4, #0x10000000     @ ADVREGEN
        str r4, [r3, #0x08]
    1:  ldr r1, [r3]            @ ISR
        tst r1, #0x1000         @ LDORDY
        beq 1b
        orr r1, r4, #0x80000000
        str r1, [r3, #0x08]     @ CR: ADCAL
    1:  ldr r1, [r3, #0x08]
        cmp r1, #0
        blt 1b
        orr r1, r4, #1
        str r1, [r3, #0x08]     @ CR: ADEN
    1:  ldr r1, [r3]
        tst r1, #1              @ ADRDY
        beq 1b
        movs r1, #0x02
        str r1, [r3, #0x1C]     @ PCSEL: channel 1
        movs r1, #0x40
        str r1, [r3, #0x30]     @ SQR1: channel 1
        ldr r7, =0x200003FC
        movs r0, #0
        str r0, [r7]
    1:  ldr r0, [r7]
        cmp r0, #0
        beq 1b

        orr r4, r4, #4          @ ADSTART
        ldr r5, =0x20000400
        ldr r6, =0x20000C00
    2:  str r4, [r3, #0x08]     @ CR
    3:  ldr r0, [r3]            @ ISR
        tst r0, #4              @ EOC
        beq 3b
        ldr r0, [r3, #0x40]     @ DR
        strh r0, [r5]
        adds r5, #2
        cmp r5, r6
        bne 2b
        b .
    "
);

const ADC4: &[u8] = thumb_asm!(
    cpu = "cortex-m33",
    "
        .p2align 2
        .word 0x20000200, reset
        .thumb_func
    reset:
        ldr r0, =0x40022000     @ FLASH_ACR: a wait state
        movs r1, #1
        str r1, [r0]
    1:  ldr r2, [r0]
        cmp r2, r1
        bne 1b
        ldr r0, =0x46020C00     @ RCC
        ldr r1, [r0]
        orr r1, r1, #0x100
        str r1, [r0]            @ CR: HSION
    1:  ldr r1, [r0]
        tst r1, #0x400          @ HSIRDY
        beq 1b
        movs r1, #1
        str r1, [r0, #0x1C]     @ CFGR1: the HSI16
        ldr r1, [r0, #0x94]
        orr r1, r1, #0x24
        str r1, [r0, #0x94]     @ AHB3ENR: PWR and ADC4
        ldr r1, [r0, #0xA8]
        orr r1, r1, #0x02
        str r1, [r0, #0xA8]     @ APB3ENR: SYSCFG
        ldr r1, [r0, #0xA8]
        ldr r2, =0x46020810     @ PWR_SVMCR: ASV
        mov r1, #0x40000000
        str r1, [r2]
        ldr r2, =0x46000404     @ SYSCFG_CFGR1: ANASWVDD
        mov r1, #0x200
        str r1, [r2]

        ldr r3, =0x46021000     @ ADC4
        mov r4, #0x10000000     @ ADVREGEN
        str r4, [r3, #0x08]     @ CR
    1:  ldr r1, [r3]            @ ISR
        tst r1, #0x1000         @ LDORDY
        beq 1b
        orr r1, r4, #0x80000000
        str r1, [r3, #0x08]     @ CR: ADCAL
    1:  ldr r1, [r3, #0x08]
        cmp r1, #0
        blt 1b
        movs r1, #0x02
        str r1, [r3, #0x28]     @ CHSELR: channel 1
        ldr r7, =0x200003FC
        movs r0, #0
        str r0, [r7]
    1:  ldr r0, [r7]
        cmp r0, #0
        beq 1b

        orr r1, r4, #1
        str r1, [r3, #0x08]     @ CR: ADEN, not to leave the ADC idle
    1:  ldr r1, [r3]
        tst r1, #1              @ ADRDY
        beq 1b
        orr r4, r4, #4          @ ADSTART
        ldr r5, =0x20000400
        ldr r6, =0x20000C00
    2:  str r4, [r3, #0x08]     @ CR
    3:  ldr r0, [r3]            @ ISR
        tst r0, #4              @ EOC
        beq 3b
        ldr r0, [r3, #0x40]     @ DR
        strh r0, [r5]
        adds r5, #2
        cmp r5, r6
        bne 2b
        b .
    "
);
