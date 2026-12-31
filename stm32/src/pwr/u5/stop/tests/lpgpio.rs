//! Tests of the LPGPIO in Stop mode: RM0456 rev 7 sections 14.1, 11.8.45 and
//! 18.4.17.

use super::dma::{LPDMA1, SRAM4};
use super::*;
use crate::dma::u5::{DINC, SINC, SWREQ};
use crate::lpgpio::reg as lpgpio;

const LPGPIO1: u32 = 0x4602_0000;
/// RCC_SRDAMR's LPGPIO1AMEN, section 11.8.45.
const LPGPIO1AMEN: u32 = 1 << 26;
/// CxTR1 for words with SINC and DINC.
const WORDS: u32 = 0b10 | 0b10 << 16;
/// CxTR2 for a block from memory to memory on the trigger 0, EXTI's line 0, as
/// that rises (table 139).
const ON_PA0: u32 = 0b01 << 24 | SWREQ;

/// The bench with LPGPIO1's P0 on PA1, as `moder` has it, and LPDMA1 to copy
/// `words` words as PA0 rises, `from` a register or SRAM4 `to` the other.
fn lpgpio_bench(moder: u32, [from, to]: [u32; 2], inc: u32, words: u32) -> Bench {
    let mut b = bench();
    b.dmas().set(EXTI_IMR1, 0).modify(RCC + AHB3ENR, 0, 1);
    b.modify(RCC + rcc::SRDAMR, 0, LPGPIO1AMEN);
    b.modify(GPIOA + 0x20, 0xF << 4, 11 << 4).modify(GPIOA, 0b11 << 2, 0b10 << 2);
    b.set(LPGPIO1 + lpgpio::MODER, moder);
    b.channel(LPDMA1, [from, to, 4 * words], WORDS | inc, ON_PA0);
    b
}

/// Section 14.1: "The low-power general-purpose input/output (LPGPIO) allows
/// the I/O control in Stop mode (down to Stop 2 mode), using DMA in
/// memory-to-memory transfer mode."
#[test]
fn the_lpdma_drives_a_pin_in_stop_mode() {
    for lpms in 0..3 {
        let bsrr = LPGPIO1 + lpgpio::BSRR;
        let mut b = lpgpio_bench(1, [SRAM4, bsrr], SINC, 3);
        b.set(SRAM4, 1).set(SRAM4 + 4, 1 << 16).set(SRAM4 + 8, 1);
        b.stop(lpms).after(Time::from_ms(1));
        assert_eq!(b.level("PA1"), Level::Low);
        let before = b.mcu.nets().history(b.mcu.pad("PA1").unwrap()).len();
        b.mcu.drive(b.pa0, Drive::High);
        b.after(Time::from_ms(1));
        let history = b.mcu.nets().history(b.mcu.pad("PA1").unwrap());
        let levels: Vec<_> = history[before..].iter().map(|&(_, level)| level).collect();
        assert_eq!(levels, [Level::High, Level::Low, Level::High], "LPMS {lpms}");
    }
}

/// The LPDMA copies LPGPIO_IDR.
#[test]
fn the_lpdma_reads_a_pin_in_stop_mode() {
    for (pull, value) in [(0b01, 1), (0b10, 0)] {
        let mut b = lpgpio_bench(0, [LPGPIO1 + lpgpio::IDR, SRAM4], DINC, 1);
        b.modify(GPIOA + 0x0C, 0b11 << 2, pull << 2).set(SRAM4, 0x55);
        b.stop(2).after(Time::from_ms(1));
        assert_eq!(b.read(SRAM4), 0x55);
        b.mcu.drive(b.pa0, Drive::High);
        b.after(Time::from_ms(1));
        assert_eq!(b.read(SRAM4), value);
    }
}

/// Section 11.8.45: with LPGPIO1AMEN at 0, "LPGPIO1 autonomous mode disabled
/// during Stop 0/1/2 mode".
#[test]
fn the_lpdma_needs_lpgpio1amen_in_stop_mode() {
    let mut b = lpgpio_bench(1, [SRAM4, LPGPIO1 + lpgpio::ODR], 0, 1);
    b.modify(RCC + rcc::SRDAMR, LPGPIO1AMEN, 0).stop(2);
    b.mcu.drive(b.pa0, Drive::High);
    let what = "an access of the LPDMA in Stop mode to what has no AMEN bit set in RCC_SRDAMR";
    assert_eq!(b.run(Time::from_ms(1)), refusal_of("LPDMA1", what));
}
