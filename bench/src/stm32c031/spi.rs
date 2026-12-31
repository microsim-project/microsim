//! SPI1 reading the W25Q16JV, a flash.
//!
//! SPI1 is on PA5 (SCK), PA6 (MISO) and PA7 (MOSI), with AF0, and PA4 is the
//! flash's /CS. SCK is PCLK / 4, 3 MHz, so a byte takes 32 cycles. Both
//! programs read [`LENGTH`] bytes with Read Data (03h) into RAM.

use microsim_asm::thumb_asm;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::{Drive, Electrical};
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, elf_parse};
use microsim_parts::memory::w25q16jv::{self, Part, Pins};
use microsim_stm32::stm32c031::{Config, Standalone, device};

use crate::benchmark::{Run, Work};

/// The bytes to read, of which the programs have the number too.
const LENGTH: usize = 1024;

/// Where the programs put them.
const BUFFER: u32 = 0x2000_0400;

/// The flash read with the core polling SPI1's status.
pub fn polled() -> Run {
    read(POLLED)
}

/// The flash read by two channels of the DMA, with the core asleep.
pub fn dma() -> Run {
    read(DMA)
}

/// The program in `elf`, run to its end on a board with the flash.
fn read(elf: &[u8]) -> Run {
    // Not a pattern that repeats after 256 bytes.
    let image: Vec<u8> = (0..LENGTH).map(|n| (n * 7 + n / 256) as u8).collect();
    let mut mcu = board(&image);
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    Box::new(move || {
        assert_eq!(mcu.run_until(Time::from_ms(100)), Ok(Stop::Halted));
        let read: Vec<_> =
            (0..LENGTH as u32).map(|n| mcu.read(BUFFER + n, Size::Byte).unwrap() as u8).collect();
        assert!(read == image, "the bytes in RAM are not those of the flash");
        Work::bytes(LENGTH as u64)
    })
}

/// A chip with the flash, which holds `image`, on SPI1.
fn board(image: &[u8]) -> Standalone {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let [cs, clk, r#do, di] = ["PA4", "PA5", "PA6", "PA7"].map(|pin| mcu.pad(pin).unwrap());
    let (sim, rails) = (&mut mcu.sim, mcu.rails);
    let (wp, hold) = (sim.net_add("WP"), sim.net_add("HOLD"));
    let resistors = sim.component_add("resistors", None);
    sim.rails_set(resistors, rails);
    // DO floats while /CS is high.
    for net in [cs, r#do, wp, hold] {
        let driver = sim.build(resistors).driver_add(net, Electrical::PLACEHOLDER);
        sim.drive(driver, Drive::PullUp);
    }
    let flash = sim.component_add("U2", Some("W25Q16JV"));
    sim.rails_set(flash, rails);
    let pins = Pins { cs, clk, di, r#do, wp, hold };
    w25q16jv::add(&mut sim.build(flash), pins, Part::Iq, w25q16jv::Timing::MAX_3V0, image);
    mcu
}

const POLLED: &[u8] = thumb_asm!(
    "
        .p2align 2
        .word 0x20000400, reset
        .thumb_func
    reset:
        ldr r0, =0x40021034     @ RCC_IOPENR: GPIOA
        movs r1, #1
        str r1, [r0]
        ldr r0, =0x40021040     @ RCC_APBENR2: SPI1EN
        ldr r1, =0x1000
        str r1, [r0]
        ldr r4, =0x50000000     @ GPIOA
        movs r1, #0x10
        str r1, [r4, #0x18]     @ BSRR: PA4 high
        ldr r1, [r4]            @ MODER: PA4 output, PA5 to PA7 AF0
        ldr r2, =0xFF00
        bics r1, r2
        ldr r2, =0xA900
        orrs r1, r2
        str r1, [r4]
        ldr r3, =0x40013000     @ SPI1
        ldr r1, =0x1700         @ CR2: FRXTH, 8 bits
        str r1, [r3, #4]
        ldr r1, =0x034C         @ CR1: SSM, SSI, SPE, PCLK / 4, MSTR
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
        ldr r0, =0x40021034     @ RCC_IOPENR: GPIOA
        movs r1, #1
        str r1, [r0]
        ldr r1, =0x101
        str r1, [r0, #4]        @ RCC_AHBENR: DMA1, and FLASH as after reset
        ldr r1, =0x1000
        str r1, [r0, #0xC]      @ RCC_APBENR2: SPI1EN
        ldr r4, =0x50000000     @ GPIOA
        movs r1, #0x10
        str r1, [r4, #0x18]     @ BSRR: PA4 high
        ldr r1, [r4]            @ MODER: PA4 output, PA5 to PA7 AF0
        ldr r2, =0xFF00
        bics r1, r2
        ldr r2, =0xA900
        orrs r1, r2
        str r1, [r4]
        ldr r3, =0x40013000     @ SPI1
        ldr r1, =0x1700         @ CR2: FRXTH, 8 bits
        str r1, [r3, #4]
        ldr r1, =0x034C         @ CR1: SSM, SSI, SPE, PCLK / 4, MSTR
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

        ldr r0, =0x40020800     @ DMAMUX: channel 1 has SPI1_RX, 2 SPI1_TX
        movs r1, #16
        str r1, [r0]
        movs r1, #17
        str r1, [r0, #4]
        ldr r5, =0x40020000     @ DMA1
        ldr r2, =0x4001300C     @ SPI1_DR
        ldr r1, =1024
        str r1, [r5, #0x0C]     @ CNDTR1
        str r1, [r5, #0x20]     @ CNDTR2
        str r2, [r5, #0x10]     @ CPAR1
        str r2, [r5, #0x24]     @ CPAR2
        ldr r1, =0x20000400
        str r1, [r5, #0x14]     @ CMAR1
        ldr r1, =zero
        str r1, [r5, #0x28]     @ CMAR2
        cpsid i                 @ the interrupt wakes the core, and is not taken
        ldr r0, =0xE000E100     @ NVIC_ISER: DMA1's channel 1
        ldr r1, =0x200
        str r1, [r0]
        movs r1, #0x83
        str r1, [r5, #0x08]     @ CCR1: MINC, TCIE, EN
        movs r1, #0x11
        str r1, [r5, #0x1C]     @ CCR2: DIR, EN
        ldr r1, =0x1703         @ CR2: FRXTH, 8 bits, TXDMAEN, RXDMAEN
        str r1, [r3, #4]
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
