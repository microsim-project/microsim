//! The RP2040's ADC, on GPIO26, input 0. Its clock is the USB PLL's 48 MHz, and
//! that of the cores the ROSC's 6.5 MHz.

use microsim_asm::thumb_asm;
use microsim_core::units::Frequency;
use microsim_rp::rp2040::{Config, Standalone, device};

use super::{SRAM, convert};
use crate::benchmark::Run;
use crate::boards::crystal_place;
use crate::rp2040::rom;

/// The core starts each conversion.
pub fn polled() -> Run {
    run(POLLED)
}

/// The ADC goes on by itself, and the DMA empties its FIFO.
pub fn dma() -> Run {
    run(DMA)
}

fn run(elf: &[u8]) -> Run {
    let mut mcu = Standalone::new(Config::new(device(), &rom(elf))).unwrap();
    let ends = ["XIN", "XOUT"].map(|pin| mcu.pad(pin).unwrap());
    crystal_place(&mut mcu.sim, ends, mcu.rails.gnd, Frequency::from_mhz(12));
    convert(mcu, "GPIO26", SRAM, 1024)
}

const POLLED: &[u8] = thumb_asm!(
    "
        ldr r0, =0x40024000     @ XOSC
        movs r1, #47
        str r1, [r0, #0x0C]     @ STARTUP: 1 ms
        ldr r1, =0xFABAA0
        str r1, [r0]            @ CTRL: ENABLE
    1:  ldr r1, [r0, #0x04]     @ STATUS: STABLE
        cmp r1, #0
        bge 1b
        ldr r0, =0x4000F000     @ RESETS, clearing
        ldr r1, =0x2101         @ PLL_USB, PADS_BANK0 and ADC
        str r1, [r0]
        ldr r0, =0x4002C000     @ PLL_USB: 12 MHz * 100 / 5 / 5
        movs r1, #100
        str r1, [r0, #0x08]     @ FBDIV_INT
        ldr r1, =0x55000
        str r1, [r0, #0x0C]     @ PRIM
        movs r1, #4
        str r1, [r0, #0x04]     @ PWR
    1:  ldr r1, [r0]            @ CS: LOCK
        cmp r1, #0
        bge 1b
        ldr r0, =0x40008060     @ CLK_ADC_CTRL: ENABLE, the USB PLL
        ldr r1, =0x800
        str r1, [r0]
        ldr r0, =0x4001C06C     @ PADS_BANK0's GPIO26: OD
        movs r1, #0x80
        str r1, [r0]
        ldr r3, =0x4004C000     @ ADC
        movs r1, #1
        str r1, [r3]            @ CS: EN
        ldr r7, =0x200003FC
        movs r0, #0
        str r0, [r7]
    1:  ldr r0, [r7]
        cmp r0, #0
        beq 1b

        movs r4, #5             @ START_ONCE, EN
        ldr r2, =0x100          @ READY
        ldr r5, =0x20000400
        ldr r6, =0x20000C00
    2:  str r4, [r3]            @ CS
    3:  ldr r0, [r3]
        tst r0, r2
        beq 3b
        ldr r0, [r3, #0x04]     @ RESULT
        strh r0, [r5]
        adds r5, #2
        cmp r5, r6
        bne 2b
        b .
    "
);

const DMA: &[u8] = thumb_asm!(
    "
        ldr r0, =0x40024000     @ XOSC
        movs r1, #47
        str r1, [r0, #0x0C]     @ STARTUP: 1 ms
        ldr r1, =0xFABAA0
        str r1, [r0]            @ CTRL: ENABLE
    1:  ldr r1, [r0, #0x04]     @ STATUS: STABLE
        cmp r1, #0
        bge 1b
        ldr r0, =0x4000F000     @ RESETS, clearing
        ldr r1, =0x2105         @ PLL_USB, PADS_BANK0, DMA and ADC
        str r1, [r0]
        ldr r0, =0x4002C000     @ PLL_USB: 12 MHz * 100 / 5 / 5
        movs r1, #100
        str r1, [r0, #0x08]     @ FBDIV_INT
        ldr r1, =0x55000
        str r1, [r0, #0x0C]     @ PRIM
        movs r1, #4
        str r1, [r0, #0x04]     @ PWR
    1:  ldr r1, [r0]            @ CS: LOCK
        cmp r1, #0
        bge 1b
        ldr r0, =0x40008060     @ CLK_ADC_CTRL: ENABLE, the USB PLL
        ldr r1, =0x800
        str r1, [r0]
        ldr r0, =0x4001C06C     @ PADS_BANK0's GPIO26: OD
        movs r1, #0x80
        str r1, [r0]
        ldr r3, =0x4004C000     @ ADC
        movs r1, #1
        str r1, [r3]            @ CS: EN
        ldr r1, =0x01000009
        str r1, [r3, #0x08]     @ FCS: THRESH = 1, DREQ_EN, EN
        ldr r5, =0x50000000     @ the DMA, channel 0
        ldr r1, =0x4004C00C
        str r1, [r5, #0x00]     @ CH0_READ_ADDR: FIFO
        ldr r1, =0x20000400
        str r1, [r5, #0x04]     @ CH0_WRITE_ADDR
        ldr r1, =1024
        str r1, [r5, #0x08]     @ CH0_TRANS_COUNT
        ldr r0, =0x50000404     @ INTE0: channel 0
        movs r1, #1
        str r1, [r0]
        ldr r1, =0x120025       @ DREQ_ADC, INCR_WRITE, half-words, EN
        str r1, [r5, #0x0C]     @ CH0_CTRL_TRIG
        cpsid i                 @ the interrupt wakes the core, and is not taken
        ldr r0, =0xE000E100     @ NVIC_ISER: DMA_IRQ_0, 11
        ldr r1, =0x800
        str r1, [r0]
        ldr r7, =0x200003FC
        movs r0, #0
        str r0, [r7]
    1:  ldr r0, [r7]
        cmp r0, #0
        beq 1b

        movs r1, #9
        str r1, [r3]            @ CS: START_MANY, EN
        wfi
        movs r1, #0
        str r1, [r3]            @ CS: off
        b .
    "
);
