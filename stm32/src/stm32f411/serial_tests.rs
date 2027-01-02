//! Tests of the STM32F411's serial interfaces on the whole chip: their clocks,
//! pins and vectors.

use microsim_asm::thumb_asm;
use microsim_core::Lines;
use microsim_core::peripheral::Size;
use microsim_core::sim::Stop;
use microsim_core::sim::net::Level;
use microsim_loader::{EM_ARM, elf_parse};

use super::*;
use crate::testing::boot0_low;

/// RM0383 rev 4 table 1.
const USART6: u32 = 0x4001_1400;
const RCC: u32 = 0x4002_3800;
const GPIOA: u32 = 0x4002_0000;

/// RCC_CFGR, RCC_AHB1ENR and RCC_APB2ENR: RM0383 rev 4 table 22.
const RCC_CFGR: u32 = RCC + 0x08;
const RCC_AHB1ENR: u32 = RCC + 0x30;
const RCC_APB2ENR: u32 = RCC + 0x44;

/// The chip with its core asleep, and GPIOA to GPIOE clocked.
fn sleeping() -> Standalone {
    put_to_sleep(boot0_low(Config::new(device()).skip_start_up()).unwrap())
}

/// `mcu` with its core asleep, and GPIOA to GPIOE clocked.
fn put_to_sleep(mut mcu: Standalone) -> Standalone {
    let elf = thumb_asm!(
        "
            .word 0x20001000, main
            .thumb_func
        main:
            wfi
            b main
        "
    );
    mcu.load(&elf_parse(elf, EM_ARM).unwrap()).unwrap();
    write(&mut mcu, RCC_AHB1ENR, 0x1F);
    mcu
}

fn write(mcu: &mut Standalone, addr: u32, value: u32) {
    mcu.write(addr, Size::Word, value).unwrap();
}

fn read(mcu: &mut Standalone, addr: u32) -> u32 {
    mcu.read(addr, Size::Word).unwrap()
}

/// Let `cycles` of HCLK pass.
fn wait(mcu: &mut Standalone, cycles: u64) {
    let time = mcu.time_of_cycle(mcu.cycles() + cycles);
    assert_eq!(mcu.advance_to(time), Ok(Stop::Deadline));
}

/// Put `pin`, such as "PA6", in alternate-function mode with `af`.
fn alternate(mcu: &mut Standalone, pin: &str, af: u32) {
    let port = GPIOA + 0x400 * u32::from(pin.as_bytes()[1] - b'A');
    let index = pin[2..].parse::<u32>().unwrap();
    let afr = port + 0x20 + index / 8 * 4;
    let value = read(mcu, afr) & !(0xF << (4 * (index % 8))) | af << (4 * (index % 8));
    write(mcu, afr, value);
    let moder = read(mcu, port) & !(0b11 << (2 * index)) | 0b10 << (2 * index);
    write(mcu, port, moder);
}

/// The changes of `pin` after the cycle `from`, by cycle.
fn edges(mcu: &Standalone, pin: &str, from: u64) -> Vec<(u64, Level)> {
    let clock = mcu.chip.clock();
    let history = mcu.nets().history(mcu.pad(pin).unwrap()).iter();
    let cycles = history.map(|&(time, level)| (clock.edge_at_or_after(time), level));
    cycles.filter(|&(cycle, _)| cycle > from).collect()
}

/// USART6 sends on PC6, as DS10314 rev 8 table 9 has it on AF8, and on PCLK2
/// (RM0383 rev 4 table 1), whatever PCLK1 is. Its data 0x55 changes the line
/// with each bit of USART_BRR's 160 cycles (section 19.3.4).
#[test]
fn usart6_sends_on_pc6_at_pclk2() {
    let mut mcu = sleeping();
    // PPRE1 111: PCLK1 is HCLK / 16 (section 6.3.3).
    write(&mut mcu, RCC_CFGR, 0b111 << 10);
    write(&mut mcu, RCC_APB2ENR, 1 << 5);
    alternate(&mut mcu, "PC6", 8);
    write(&mut mcu, USART6 + 0x08, 160);
    // UE and TE.
    write(&mut mcu, USART6 + 0x0C, 1 << 13 | 1 << 3);
    wait(&mut mcu, 12 * 160);
    let from = mcu.cycles();
    write(&mut mcu, USART6 + 0x04, 0x55);
    wait(&mut mcu, 12 * 160);
    let edges = edges(&mcu, "PC6", from - 1);
    assert_eq!(edges[0].1, Level::Low);
    let widths: Vec<_> = edges.windows(2).map(|pair| pair[1].0 - pair[0].0).collect();
    assert_eq!(widths, [160; 9]);
}

/// RM0383 rev 4 table 37: USART6 has the interrupt 71. TXE is set after reset,
/// and requests it with TXEIE, bit 7 of USART_CR1 (section 19.6.4).
#[test]
fn usart6_requests_interrupt_71() {
    let mut mcu = sleeping();
    write(&mut mcu, RCC_APB2ENR, 1 << 5);
    write(&mut mcu, USART6 + 0x0C, 1 << 13 | 1 << 7);
    wait(&mut mcu, 10);
    assert_eq!(*mcu.chip.io.interrupts(mcu.cycles()), Lines::line(71));
}

mod dma;
mod i2c;
mod spi;
