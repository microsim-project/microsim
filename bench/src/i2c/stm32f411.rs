//! The STM32F411's I2C1, of the older kind, polled.
//!
//! It is on PB6 (SCL) and PB7 (SDA), with AF4. SCL is low for 28 and high for
//! 14 periods of PCLK1, 16 MHz.

use microsim_asm::thumb_asm;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_stm32::stm32f411::{Config, Standalone, device};

use super::{Pins, read};
use crate::benchmark::Run;
use crate::memory::Buffer;

const PINS: Pins = Pins { scl: "PB6", sda: "PB7" };
const BUFFER: Buffer = Buffer { address: 0x2000_0400, size: 1024 };

pub fn polled() -> Run {
    let config = Config::new(device()).skip_start_up();
    let mcu = Standalone::wired(config, |_, rails, chip| chip.pad("BOOT0", rails.gnd));
    let mut mcu = mcu.unwrap();
    mcu.load(&elf_parse(POLLED, EM_ARM).unwrap()).unwrap();
    read(mcu, PINS, BUFFER)
}

const POLLED: &[u8] = thumb_asm!(
    "
        .p2align 2
        .word 0x20000400, reset
        .thumb_func
    reset:
        ldr r0, =0x40023800     @ RCC
        movs r1, #2
        str r1, [r0, #0x30]     @ AHB1ENR: GPIOB
        ldr r1, =0x00200000
        str r1, [r0, #0x40]     @ APB1ENR: I2C1EN
        ldr r0, =0x40020400     @ GPIOB
        movs r1, #0xC0
        str r1, [r0, #4]        @ OTYPER: open-drain
        ldr r1, =0x44000000
        str r1, [r0, #0x20]     @ AFRL: PB6 and PB7 AF4
        ldr r1, [r0]            @ MODER: PB6 and PB7 alternate
        ldr r2, =0xA000
        orrs r1, r2
        str r1, [r0]
        ldr r3, =0x40005400     @ I2C1
        movs r1, #16
        str r1, [r3, #0x04]     @ CR2: PCLK1 in MHz
        ldr r1, =0x800E
        str r1, [r3, #0x1C]     @ CCR: FS, 14
        movs r1, #5
        str r1, [r3, #0x20]     @ TRISE: 300 ns
        movs r1, #1
        str r1, [r3]            @ CR1: PE

        ldr r1, =0x0501
        movs r4, #0xA0          @ the EEPROM at 0x50, to write
        bl address
        movs r2, #0x80          @ TXE
        bl wait
        movs r1, #0
        str r1, [r3, #0x10]     @ DR
        bl wait
        movs r1, #0
        str r1, [r3, #0x10]
        movs r2, #0x04          @ BTF
        bl wait
        ldr r1, =0x0501
        movs r4, #0xA1          @ and to read
        bl address

        ldr r5, =0x20000400
        ldr r6, =0x200007FF
        movs r2, #0x40          @ RXNE
    1:  bl wait
        ldr r1, [r3, #0x10]
        strb r1, [r5]
        adds r5, r5, #1
        cmp r5, r6
        bne 1b
        ldr r1, =0x0201         @ the last: CR1: STOP and PE, without ACK
        str r1, [r3]
        bl wait
        ldr r1, [r3, #0x10]
        strb r1, [r5]
        b .

    address:                    @ START, with r1 for CR1, and then r4
        mov r7, lr
        str r1, [r3]            @ CR1: ACK, START, PE
        movs r2, #0x01          @ SB
        bl wait
        str r4, [r3, #0x10]
        movs r2, #0x02          @ ADDR
        bl wait
        ldr r1, [r3, #0x18]     @ SR2, which clears ADDR
        bx r7

    wait:                       @ until one of the flags in r2 is set
        ldr r0, [r3, #0x14]     @ SR1
        tst r0, r2
        beq wait
        bx lr
    "
);
