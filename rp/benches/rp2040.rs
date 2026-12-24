//! How fast the RP2040 runs, on work that is mostly its peripherals':
//!
//! - `toggle`: toggling GPIO0 through the SIO in a busy loop, a pin write every
//!   few cycles.
//! - `uart`: sending over UART0 without a pause, polling its flags.
//! - `spi`: exchanging one word after the other over SPI0, polling its status.
//!
//! ```text
//! cargo bench -p microsim-rp --bench rp2040              # all
//! cargo bench -p microsim-rp --bench rp2040 -- toggle    # one
//! ```
//!
//! Each runs several times, and the fastest run counts: the others were
//! slowed by something else on the machine. The programs are in the boot ROM's
//! place, so nothing runs from flash. The core has benchmarks of its own, those
//! of `microsim-stm32`.

#![expect(
    clippy::disallowed_methods,
    clippy::print_stdout,
    reason = "a benchmark measures wall time and prints what it measured"
)]

use std::time::{Duration, Instant};

use microsim_asm::thumb_asm;
use microsim_core::sim::Time;
use microsim_loader::{EM_ARM, parse_elf};
use microsim_rp::rp2040::{Config, Standalone, Stop, device};

const RUNS: usize = 5;

/// The simulated time of each run.
const TIME: Time = Time::from_ms(50);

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

/// A boot ROM that starts the program in `elf`, with the stack at the top of
/// the SRAM.
fn rom(elf: &[u8]) -> Vec<u8> {
    let segments = parse_elf(elf, EM_ARM).unwrap();
    let [program] = &segments[..] else { panic!("the program is one segment") };
    let mut rom = vec![0; 0x4000];
    rom[..4].copy_from_slice(&0x2004_2000_u32.to_le_bytes());
    rom[4..8].copy_from_slice(&0x0000_0101_u32.to_le_bytes());
    rom[0x100..0x100 + program.data.len()].copy_from_slice(&program.data);
    rom
}

/// Run `rom` for [`TIME`]. The cycles it ran, and how often `pin` changed.
fn run(rom: &[u8], pin: &str) -> (u64, usize) {
    let mut chip = Standalone::new(Config::new(device(), rom)).unwrap();
    assert_eq!(chip.run_until(TIME), Ok(Stop::Deadline));
    (chip.cycles(), chip.nets().history(chip.pad(pin).unwrap()).len())
}

fn main() {
    // Each with a pin that shows it at work.
    let benches =
        [("toggle", toggle(), "GPIO0"), ("uart", uart(), "GPIO0"), ("spi", spi(), "GPIO2")];
    // Names to run, as arguments. All of them if none. Cargo passes
    // `--bench`.
    let only: Vec<String> = std::env::args().skip(1).filter(|arg| arg != "--bench").collect();
    println!("{:>8} {:>12} {:>14} {:>14}", "bench", "wall", "cycles", "M cycles/s");
    for (name, elf, pin) in benches {
        if !only.is_empty() && !only.iter().any(|wanted| wanted == name) {
            continue;
        }
        let rom = rom(elf);
        let (mut best, mut cycles) = (Duration::MAX, 0);
        for _ in 0..RUNS {
            let start = Instant::now();
            let (ran, changes) = run(&rom, pin);
            best = best.min(start.elapsed());
            assert!(changes > 1000, "{name} changed {pin} only {changes} times");
            cycles = ran;
        }
        let rate = cycles as f64 / best.as_secs_f64() / 1e6;
        println!("{name:>8} {:>10.2}ms {cycles:>14} {rate:>14.1}", best.as_secs_f64() * 1e3);
    }
}
