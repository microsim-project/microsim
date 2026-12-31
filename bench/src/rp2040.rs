//! The RP2040, on work that is mostly its peripherals'.
//!
//! The programs are in the boot ROM's place, so nothing runs from flash.

use microsim_asm::thumb_asm;
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, elf_parse};
use microsim_rp::rp2040::{Config, Standalone, Stop, device};

use crate::benchmark::{Benchmark, Run, Work};

// Each with a pin that shows it at work.
pub const BENCHMARKS: &[Benchmark] = &[
    Benchmark { name: "rp2040/toggle", prepare: || prepare(toggle(), "GPIO0") },
    Benchmark { name: "rp2040/uart", prepare: || prepare(uart(), "GPIO0") },
    Benchmark { name: "rp2040/spi", prepare: || prepare(spi(), "GPIO2") },
];

/// The simulated time of each run.
const TIME: Time = Time::from_ms(10);

/// The chip with the program in `elf`, to run for [`TIME`], in which `pin`
/// changes all the time.
fn prepare(elf: &[u8], pin: &'static str) -> Run {
    let mut chip = Standalone::new(Config::new(device(), &rom(elf))).unwrap();
    Box::new(move || {
        assert_eq!(chip.run_until(TIME), Ok(Stop::Deadline));
        let changes = chip.nets().history(chip.pad(pin).unwrap()).len();
        assert!(changes > 1000, "{pin} changed only {changes} times");
        Work::cycles(chip.cycles())
    })
}

/// Toggles GPIO0 for ever.
fn toggle() -> &'static [u8] {
    thumb_asm!(
        "
            ldr r0, =0x4000F000     @ RESETS, clearing
            ldr r1, =0x120          @ IO_BANK0 and PADS_BANK0
            str r1, [r0]
            ldr r0, =0x40014000     @ IO_BANK0
            movs r1, #5             @ the SIO
            str r1, [r0, #0x04]     @ GPIO0_CTRL
            ldr r0, =0xD0000000     @ the SIO
            movs r1, #1
            str r1, [r0, #0x24]     @ GPIO_OE_SET
        1:  str r1, [r0, #0x1C]     @ GPIO_OUT_XOR
            b 1b
        "
    )
}

/// Sends 0x55 over UART0 for ever, in bits of 64 cycles.
fn uart() -> &'static [u8] {
    thumb_asm!(
        "
            ldr r0, =0x4000F000     @ RESETS, clearing
            ldr r1, =0x400120       @ UART0, IO_BANK0 and PADS_BANK0
            str r1, [r0]
            ldr r0, =0x40008000     @ CLOCKS
            ldr r1, =0x800          @ ENABLE
            str r1, [r0, #0x48]     @ CLK_PERI_CTRL
            ldr r0, =0x40014000     @ IO_BANK0
            movs r1, #2             @ a UART
            str r1, [r0, #0x04]     @ GPIO0_CTRL
            ldr r0, =0x40034000     @ UART0
            movs r1, #4
            str r1, [r0, #0x24]     @ UARTIBRD
            movs r1, #0x70          @ 8 bits, with the FIFOs
            str r1, [r0, #0x2C]     @ UARTLCR_H
            ldr r1, =0x301          @ RXE, TXE and UARTEN
            str r1, [r0, #0x30]     @ UARTCR
            movs r1, #0x55
            movs r2, #0x20          @ TXFF
        1:  ldr r3, [r0, #0x18]     @ UARTFR
            tst r3, r2
            bne 1b
            str r1, [r0]            @ UARTDR
            b 1b
        "
    )
}

/// Exchanges words of 8 bits over SPI0 for ever, in bits of 4 cycles.
fn spi() -> &'static [u8] {
    thumb_asm!(
        "
            ldr r0, =0x4000F000     @ RESETS, clearing
            ldr r1, =0x10120        @ SPI0, IO_BANK0 and PADS_BANK0
            str r1, [r0]
            ldr r0, =0x40008000     @ CLOCKS
            ldr r1, =0x800          @ ENABLE
            str r1, [r0, #0x48]     @ CLK_PERI_CTRL
            ldr r0, =0x40014000     @ IO_BANK0
            movs r1, #1             @ an SPI
            str r1, [r0, #0x04]     @ GPIO0_CTRL to GPIO3_CTRL: RX, CSn, SCK, TX
            str r1, [r0, #0x0C]
            str r1, [r0, #0x14]
            str r1, [r0, #0x1C]
            ldr r0, =0x4003C000     @ SPI0
            movs r1, #2
            str r1, [r0, #0x10]     @ SSPCPSR
            ldr r1, =0x107          @ SCR 1, 8 bits
            str r1, [r0]            @ SSPCR0
            movs r1, #2             @ SSE
            str r1, [r0, #0x04]     @ SSPCR1
            movs r1, #0x55
            movs r2, #4             @ RNE
        1:  str r1, [r0, #0x08]     @ SSPDR
        2:  ldr r3, [r0, #0x0C]     @ SSPSR
            tst r3, r2
            beq 2b
            ldr r3, [r0, #0x08]     @ SSPDR
            b 1b
        "
    )
}

/// Has core 1 sleep for good, and core 0 go on at 0x200.
fn start() -> &'static [u8] {
    thumb_asm!(
        "
            ldr r0, =0xD0000000     @ the SIO
            ldr r0, [r0]            @ CPUID
            cmp r0, #0
            beq 2f
            cpsid i
        1:  wfi
            b 1b
        2:  ldr r0, =0x201
            bx r0
        "
    )
}

/// The code of the program in `elf`.
fn code(elf: &[u8]) -> Vec<u8> {
    let segments = elf_parse(elf, EM_ARM).unwrap();
    let [program] = &segments[..] else { panic!("the program is one segment") };
    program.data.clone()
}

/// A boot ROM that starts the program in `elf` on core 0, with the stack at the
/// top of the SRAM.
fn rom(elf: &[u8]) -> Vec<u8> {
    let mut rom = vec![0; 0x4000];
    rom[..4].copy_from_slice(&0x2004_2000_u32.to_le_bytes());
    rom[4..8].copy_from_slice(&0x0000_0101_u32.to_le_bytes());
    for (at, program) in [(0x100, code(start())), (0x200, code(elf))] {
        rom[at..at + program.len()].copy_from_slice(&program);
    }
    rom
}
