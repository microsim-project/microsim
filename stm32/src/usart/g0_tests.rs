//! The STM32G071's USART2 on SYSCLK, on a whole chip whose core sleeps while
//! the test writes registers, as a debugger would.

use microsim_arm::mcu::Standalone;
use microsim_asm::thumb_asm;
use microsim_core::sim::{Stop, Time};
use microsim_loader::{EM_ARM, parse_elf};

use super::*;
use crate::stm32g071::{Config, device};

const USART2: u32 = 0x4000_4400;
const RCC_CFGR: u32 = 0x4002_1008;
const RCC_APBENR1: u32 = 0x4002_103C;
const RCC_CCIPR: u32 = 0x4002_1054;

/// USART2 on SYSCLK counts SYSCLK's cycles with the APB prescaler at 4: BRR =
/// 16 makes bits of 16 HCLK cycles, where on PCLK they would last 64.
///
/// RM0444 rev 6 section 5.4.21: USART2SEL 01 selects SYSCLK. DS12232 rev 5
/// table 13: USART2_TX is PA2's AF1.
#[test]
fn usart2_on_sysclk_counts_sysclk_with_an_apb_prescaler() {
    let mut mcu = Standalone::new(Config::new(device()).skip_start_up()).unwrap();
    let elf = thumb_asm!(
        "
        .word 0x20001000, main
        .thumb_func
    main:
        wfi
        b main
    "
    );
    mcu.load(&parse_elf(elf, EM_ARM).unwrap()).unwrap();
    let mut w = |addr: u32, value: u32| mcu.write(addr, Size::Word, value).unwrap();
    w(0x4002_1034, 1); // RCC_IOPENR: GPIOA
    w(RCC_CCIPR, 0b01 << 2);
    w(RCC_APBENR1, 1 << 17);
    w(RCC_CFGR, 0b101 << 12);
    w(0x5000_0020, 0x0000_0100); // GPIOA_AFRL: PA2 on AF1
    w(0x5000_0000, 0xEBFF_FFEF); // GPIOA_MODER: PA2 alternate
    w(USART2 + reg::BRR, 16);
    w(USART2 + reg::CR1, UE | TE);
    w(USART2 + reg::TDR, 0x55);
    let start = mcu.now();
    // A bit lasts 1 µs: the idle frame and the byte take 20.
    let end = start + Time::from_us(25);
    assert_eq!(mcu.advance_to(end), Ok(Stop::Deadline));
    let pa2 = mcu.pad("PA2").unwrap();
    let clock = mcu.chip.clock();
    let history = mcu.nets().history(pa2).iter();
    let edges: Vec<_> = history.filter(|&&(time, _)| time > start).map(|&(time, _)| time).collect();
    // The byte's alternating bits, from the start bit to the stop bit.
    let lengths: Vec<_> = edges
        .windows(2)
        .map(|pair| clock.edge_at_or_after(pair[1]) - clock.edge_at_or_after(pair[0]))
        .collect();
    assert_eq!(lengths, [16; 9], "{edges:?}");
}
