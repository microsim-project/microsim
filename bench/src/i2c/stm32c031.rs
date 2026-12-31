//! The STM32C031's I2C1, polled.
//!
//! It is on PB6 (SCL) and PB7 (SDA), with AF6. TIMINGR has SCL low for 17 and
//! high for 8 periods of PCLK, 12 MHz, and what the I2C takes to see its edges.

use microsim_asm::thumb_asm;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::stm32c031::{Config, Standalone, device};

use super::{Pins, read};
use crate::benchmark::Run;
use crate::memory::Buffer;

const PINS: Pins = Pins { scl: "PB6", sda: "PB7" };
const BUFFER: Buffer = Buffer { address: 0x2000_0400, size: 1024 };

pub fn polled() -> Run {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    mcu.load(&elf_parse(POLLED, EM_ARM).unwrap()).unwrap();
    read(mcu, PINS, BUFFER)
}

const POLLED: &[u8] = thumb_asm!(
    "
        .p2align 2
        .word 0x20000400, reset
        .thumb_func
    reset:
        ldr r0, =0x40021034     @ RCC_IOPENR: GPIOB
        movs r1, #2
        str r1, [r0]
        ldr r1, =0x00200000
        str r1, [r0, #0x08]     @ RCC_APBENR1: I2C1EN
        ldr r0, =0x50000400     @ GPIOB
        movs r1, #0xC0
        str r1, [r0, #4]        @ OTYPER: open-drain
        ldr r1, =0x66000000
        str r1, [r0, #0x20]     @ AFRL: PB6 and PB7 AF6
        ldr r1, [r0]            @ MODER: PB6 and PB7 alternate
        ldr r2, =0xF000
        bics r1, r2
        ldr r2, =0xA000
        orrs r1, r2
        str r1, [r0]
        ldr r3, =0x40005400     @ I2C1
        ldr r1, =0x00300710
        str r1, [r3, #0x10]     @ TIMINGR
        movs r1, #1
        str r1, [r3]            @ CR1: PE

        ldr r1, =0x000220A0     @ CR2: 2 bytes to 0x50, START
        str r1, [r3, #4]
        movs r2, #2             @ TXIS
        bl wait
        movs r1, #0
        str r1, [r3, #0x28]     @ TXDR
        bl wait
        movs r1, #0
        str r1, [r3, #0x28]
        movs r2, #0x40          @ TC
        bl wait

        ldr r5, =0x20000400
        ldr r6, =0x20000800
        ldr r1, =0x018024A0     @ CR2: 128 bytes from 0x50, START, RELOAD
    1:  str r1, [r3, #4]
        movs r7, #128
        movs r2, #4             @ RXNE
    2:  bl wait
        ldr r1, [r3, #0x24]     @ RXDR
        strb r1, [r5]
        adds r5, r5, #1
        subs r7, r7, #1
        bne 2b
        cmp r5, r6
        beq done
        movs r2, #0x80          @ TCR
        bl wait
        ldr r1, =0x018004A0     @ CR2: 128 more, RELOAD
        ldr r0, =0x20000780
        cmp r5, r0
        bne 1b
        ldr r1, =0x028004A0     @ CR2: the last 128, AUTOEND
        b 1b
    done:
        b .

    wait:                       @ until one of the flags in r2 is set
        ldr r0, [r3, #0x18]     @ ISR
        tst r0, r2
        beq wait
        bx lr
    "
);
