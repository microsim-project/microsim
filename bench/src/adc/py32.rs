//! The two kinds of ADC of the PY32: that of the PY32F030, which is much like
//! the STM32F0's, and that of the PY32F072, much like the STM32F1's. Both are
//! on PA1, channel 1. Their clock is PCLK, 8 MHz, for the first, and a quarter
//! of it for the second.

use microsim_asm::thumb_asm;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_py32::{py32f030, py32f072};

use super::{SRAM, convert};
use crate::benchmark::Run;

/// The ADC goes on once a result is read.
pub fn py32f030() -> Run {
    let config = py32f030::Config::new(py32f030::device()).skip_start_up();
    let mut mcu = py32f030::Standalone::new(config).unwrap();
    mcu.load(&elf_parse(PY32F030, EM_ARM).unwrap()).unwrap();
    convert(mcu, "PA1", SRAM, 1024)
}

/// The core starts each conversion.
pub fn py32f072() -> Run {
    let config = py32f072::Config::new(py32f072::device()).skip_start_up();
    let mut mcu = py32f072::Standalone::new(config).unwrap();
    mcu.load(&elf_parse(PY32F072, EM_ARM).unwrap()).unwrap();
    convert(mcu, "PA1", SRAM, 1024)
}

const PY32F030: &[u8] = thumb_asm!(
    "
        .p2align 2
        .word 0x20000200, reset
        .thumb_func
    reset:
        ldr r0, =0x40021040     @ RCC_APBENR2: ADC
        ldr r1, =0x100000
        str r1, [r0]
        ldr r3, =0x40012400     @ ADC
        ldr r1, =0x80000000
        str r1, [r3, #0x08]     @ CR: ADCAL
    1:  ldr r1, [r3, #0x08]
        cmp r1, #0
        blt 1b
        movs r1, #0x02
        str r1, [r3, #0x28]     @ CHSELR: channel 1
        ldr r1, =0x6000
        str r1, [r3, #0x0C]     @ CFGR1: WAIT, CONT
        movs r1, #1
        str r1, [r3, #0x08]     @ CR: ADEN
        ldr r7, =0x200003FC
        movs r0, #0
        str r0, [r7]
    1:  ldr r0, [r7]
        cmp r0, #0
        beq 1b

        movs r2, #4             @ EOC, and ADSTART
        str r2, [r3, #0x08]     @ CR
        ldr r5, =0x20000400
        ldr r6, =0x20000C00
    2:  ldr r0, [r3]            @ ISR
        tst r0, r2
        beq 2b
        ldr r0, [r3, #0x40]     @ DR
        strh r0, [r5]
        adds r5, #2
        cmp r5, r6
        bne 2b
        movs r0, #0x10
        str r0, [r3, #0x08]     @ CR: ADSTP
        b .
    "
);

const PY32F072: &[u8] = thumb_asm!(
    "
        .p2align 2
        .word 0x20000200, reset
        .thumb_func
    reset:
        ldr r0, =0x40021000     @ RCC
        ldr r1, [r0]
        ldr r2, =0x200000
        orrs r1, r2
        str r1, [r0]            @ CR: ADC_DIV, PCLK / 4, or a calibration fails
        ldr r1, =0x200
        str r1, [r0, #0x40]     @ APBENR2: ADC
        ldr r3, =0x40012400     @ ADC
        movs r2, #0x04
        str r2, [r3, #0x08]     @ CR2: CAL
    1:  ldr r1, [r3, #0x08]
        tst r1, r2
        bne 1b
        movs r1, #1
        str r1, [r3, #0x38]     @ SQR3: channel 1
        ldr r1, =0x1E0001
        str r1, [r3, #0x08]     @ CR2: EXTTRIG, EXTSEL for SWSTART, ADON
        ldr r7, =0x200003FC
        movs r0, #0
        str r0, [r7]
    1:  ldr r0, [r7]
        cmp r0, #0
        beq 1b

        ldr r4, =0x5E0001       @ the same with SWSTART
        movs r2, #2             @ EOC
        ldr r5, =0x20000400
        ldr r6, =0x20000C00
    2:  str r4, [r3, #0x08]     @ CR2
    3:  ldr r0, [r3]            @ SR
        tst r0, r2
        beq 3b
        ldr r0, [r3, #0x50]     @ DR
        strh r0, [r5]
        adds r5, #2
        cmp r5, r6
        bne 2b
        b .
    "
);
