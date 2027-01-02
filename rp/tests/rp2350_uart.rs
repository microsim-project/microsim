//! The RP2350's UARTs: their pins, interrupts and clock.
//!
//! Section and table numbers are those of the RP2350 datasheet, build
//! f6dffdf503a8. What they have in common with the RP2040's has tests of its
//! own in `src/uart.rs`.

use microsim_core::sim::Time;
use microsim_core::sim::net::{Drive, Level};
use microsim_loader::{EM_RISCV, elf_parse};
use microsim_riscv::Size::Word;
use microsim_rp::rp2350::{Standalone, Stop};

use crate::rp2350::{CLR, asm, config, unmodelled, with, x};
use crate::rp2350_gpio::{host_add, pin_use};

const RESETS: u32 = 0x4002_0000;
/// IO_BANK0, PADS_BANK0, UART0 and UART1 in RESET (table 567).
const PERIPHERALS: u32 = 1 << 6 | 1 << 9 | 0b11 << 26;
const CLK_PERI_CTRL: u32 = 0x4001_0048;
const CLK_PERI_DIV: u32 = 0x4001_004C;
/// ENABLE of CLK_PERI_CTRL, whose AUXSRC after reset is `clk_sys` (table 597).
const ENABLE: u32 = 1 << 11;

/// The functions of a pin that are a UART (table 678).
const FUNC_UART: u32 = 2;
const FUNC_UART_AUX: u32 = 11;

const UARTS: [u32; 2] = [0x4007_0000, 0x4007_8000];
const UARTDR: u32 = 0x00;
const UARTFR: u32 = 0x18;
const UARTIBRD: u32 = 0x24;
const UARTLCR_H: u32 = 0x2C;
const UARTCR: u32 = 0x30;
/// RXFE of UARTFR (table 1084).
const RXFE: u32 = 1 << 4;

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Word).unwrap()
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Word, value).unwrap();
}

/// An RP2350B in a loop, with both UARTs enabled, for 8 data bits with their
/// FIFOs, at a divisor of 1: a bit is 16 cycles of `clk_peri`, which is the
/// ring oscillator's 11 MHz.
fn chip() -> Standalone {
    let mut mcu = Standalone::new(config().part("RP2350B")).unwrap();
    mcu.load(&elf_parse(asm!("1: addi a0, a0, 1\nj 1b"), EM_RISCV).unwrap()).unwrap();
    write(&mut mcu, RESETS + CLR, PERIPHERALS);
    write(&mut mcu, CLK_PERI_CTRL, ENABLE);
    for uart in UARTS {
        write(&mut mcu, uart + UARTIBRD, 1);
        write(&mut mcu, uart + UARTLCR_H, 0x70);
        write(&mut mcu, uart + UARTCR, 0x301);
    }
    mcu
}

fn run(mcu: &mut Standalone, cycles: u64) {
    let until = mcu.time_of_cycle(mcu.cycles() + cycles);
    mcu.advance_to(until).unwrap();
}

/// The UART of GPIO `pin`, by table 678.
fn uart_of(pin: u32) -> usize {
    match pin {
        0..=3 | 12..=19 | 28..=35 | 44..=47 => 0,
        _ => 1,
    }
}

/// Table 678: in each four pins the first is a UART's TX as function 2, and the
/// third as function 11.
#[test]
fn every_transmit_pin_has_the_data_of_its_uart() {
    for (index, uart) in UARTS.into_iter().enumerate() {
        let mut mcu = chip();
        for pin in (0..48).step_by(4) {
            pin_use(&mut mcu, pin, FUNC_UART);
            pin_use(&mut mcu, pin + 2, FUNC_UART_AUX);
        }
        write(&mut mcu, uart + UARTDR, 0);
        run(&mut mcu, 40);
        for pin in (0..48).step_by(2) {
            // The start bit and the data are low, and a UART that is idle high.
            let sends = uart_of(pin) == index;
            let level = mcu.nets().level(mcu.pad(&format!("GPIO{pin}")).unwrap());
            assert_eq!(level, if sends { Level::Low } else { Level::High }, "GPIO{pin}");
        }
    }
}

/// Table 678: in each four pins the second is a UART's RX as function 2, and
/// the fourth as function 11.
#[test]
fn every_receive_pin_gives_its_uart_the_data() {
    for pin in (1..48).step_by(2) {
        let mut mcu = chip();
        let host = host_add(&mut mcu, &format!("GPIO{pin}"));
        mcu.driver_schedule(host, Drive::High, mcu.now());
        run(&mut mcu, 2);
        pin_use(&mut mcu, pin, if pin % 4 == 1 { FUNC_UART } else { FUNC_UART_AUX });
        run(&mut mcu, 2);
        // The start bit, 0x35 from its lowest bit on, and the stop bit.
        let start = mcu.cycles() + 2;
        for (bit, high) in [0, 1, 0, 1, 0, 1, 1, 0, 0, 1].into_iter().enumerate() {
            let drive = if high == 1 { Drive::High } else { Drive::Low };
            mcu.driver_schedule(host, drive, mcu.time_of_cycle(start + 16 * bit as u64));
        }
        run(&mut mcu, 180);
        let uart = uart_of(pin);
        assert_eq!(read(&mut mcu, UARTS[uart] + UARTDR), 0x35, "GPIO{pin}");
        assert_ne!(read(&mut mcu, UARTS[1 - uart] + UARTFR) & RXFE, 0, "GPIO{pin}");
    }
}

/// Table 678: function 2 of GPIO2 and GPIO3 is a UART's CTS and RTS, for the
/// hardware flow control, which has no model. GPIO0 and GPIO1 have no function
/// 11.
#[test]
fn flow_control_is_not_modelled() {
    let mut mcu = chip();
    let ctrl = |pin: u32| 0x4002_8004 + 8 * pin;
    for pin in [2, 3] {
        let what = "a pin for a UART's hardware flow control";
        let selected = unmodelled(mcu.write(ctrl(pin), Word, FUNC_UART));
        assert_eq!(selected, ("IO_BANK0".into(), what));
    }
    for pin in [0, 1] {
        let what = "a function of a pin other than the SIO, an SPI, a UART, an I2C, PWM and PIO";
        let selected = unmodelled(mcu.write(ctrl(pin), Word, FUNC_UART_AUX));
        assert_eq!(selected, ("IO_BANK0".into(), what));
    }
}

/// Section 12.1: "The UARTCLK is driven from clk_peri", which has a divider on
/// the RP2350: "0 -> max+1" (table 595).
#[test]
fn the_divider_of_clk_peri_slows_the_bits() {
    for (divisor, cycles) in [(1, 16), (2, 32), (3, 48), (0, 64)] {
        let mut mcu = chip();
        pin_use(&mut mcu, 0, FUNC_UART);
        write(&mut mcu, CLK_PERI_DIV, divisor << 16);
        run(&mut mcu, 10);
        write(&mut mcu, UARTS[0] + UARTDR, 0xFF);
        let from = mcu.now();
        run(&mut mcu, 200);
        let levels = mcu.nets().history(mcu.pad("GPIO0").unwrap());
        let changes: Vec<Time> =
            levels.iter().filter(|(time, _)| *time >= from).map(|&(time, _)| time).collect();
        let [start, first] = changes[..] else { panic!("{changes:?}") };
        let bit = mcu.time_of_cycle(cycles) - mcu.time_of_cycle(0);
        let difference = (first - start).as_ps().abs_diff(bit.as_ps());
        assert!(difference < 1_000, "{divisor}: {:?}", first - start);
    }
}

/// Table 95: UART0_IRQ is interrupt 33 and UART1_IRQ interrupt 34. The transmit
/// interrupt is raised as the FIFO empties past its trigger level (section
/// 12.1.6.3).
#[test]
fn each_uart_has_its_interrupt() {
    let mut mcu = with(asm!(
        "
        .equ MEIPA, 0xBE1
        li t0, 0x40023000           # RESET, at the alias that clears
        li t1, 0x0C000000
        sw t1, 0(t0)
        li t0, 0x40010000
        li t1, 1 << 11
        sw t1, 0x48(t0)             # CLK_PERI_CTRL
        li t0, 0x40070000
        call transmit
        csrrs a0, MEIPA, t3
        li t0, 0x40078000
        call transmit
        csrrs a1, MEIPA, t3
        j .
    transmit:
        li t1, 1
        sw t1, 0x24(t0)             # UARTIBRD
        li t1, 0x70
        sw t1, 0x2C(t0)             # UARTLCR_H
        li t1, 1 << 5
        sw t1, 0x38(t0)             # UARTIMSC
        li t1, 0x301
        sw t1, 0x30(t0)             # UARTCR
        sw zero, 0x34(t0)           # UARTIFLS: 4 characters
        li t1, 6
    1:
        sw zero, 0(t0)              # UARTDR
        addi t1, t1, -1
        bnez t1, 1b
        li t1, 1000
    1:
        addi t1, t1, -1
        bnez t1, 1b
        li t3, 2                    # The window of interrupts 32 to 47.
        ret
        "
    ));
    assert_eq!(mcu.run(20_000), Ok(Stop::Halted));
    let pending = |register: usize| x(&mcu, register) >> 16;
    assert_eq!([pending(10), pending(11)], [1 << 1, 1 << 1 | 1 << 2]);
}
