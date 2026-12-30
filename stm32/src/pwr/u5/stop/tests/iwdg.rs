//! Tests of the IWDG's early interrupt in Stop mode: RM0456 rev 7 sections
//! 23.3 and 61.6.

use super::dma::{GPDMA1, SRAM1, gpdma_on_pa0};
use super::*;
use crate::dma::u5::{EN, TCF, reg as channel};
use crate::iwdg::u5::{EWCR, EWIC, EWIE, EWIF};

const IWDG_SR: u32 = IWDG + 0x0C;
/// Table 186.
const IWDG_IRQ: u32 = 1 << 27;
/// Table 189.
const LINE: u32 = 1 << 25;

/// The bench with the watchdog's early interrupt enabled, 32 ms from about now,
/// with `line` under EXTI for rising edges.
///
/// The LSI is at 32 kHz, the prescaler divides by 4, and the counter goes from
/// 0xFFF to EWIT - 1, which is 256 steps on.
fn early(line: u32) -> Bench {
    let mut b = bench();
    early_enable(&mut b, line);
    b
}

fn early_enable(b: &mut Bench, line: u32) {
    b.set(IWDG, 0xCCCC).set(IWDG, 0x5555).set(IWDG + EWCR, EWIE | 0xF00);
    b.modify(EXTI, 0, line).modify(EXTI_IMR1, 0, line).modify(ISER, 0, IWDG_IRQ);
    // The LSI starts, and the update and the refresh end.
    b.after(Time::from_ms(1));
}

/// Whether the vector of the IWDG is requested.
fn requested(b: &Bench) -> bool {
    b.mcu.chip.io.interrupts(b.mcu.cycles()).low() & u64::from(IWDG_IRQ) != 0
}

/// The early interrupt wakes the chip as an edge on EXTI's line 25, whose
/// pending bit is cleared apart from EWIF.
///
/// RM0456 rev 7 table 625: "IWDG interrupts cause the device exit the Stop
/// mode", and table 189 has "IWDG early interrupt" on the configurable line 25.
#[test]
fn the_iwdgs_early_interrupt_wakes_the_chip_through_exti() {
    for lpms in 0..=2 {
        let mut b = early(LINE);
        b.stop(lpms).after(Time::from_ms(30));
        assert!(b.stopped(), "Stop {lpms}");
        b.after(Time::from_ms(2));
        assert!(!b.stopped(), "Stop {lpms}");
        assert_eq!((b.read(IWDG_SR), b.read(EXTI_RPR1)), (EWIF, LINE));
        b.set(IWDG, 0x5555).set(IWDG + EWCR, EWIC | EWIE | 0xF00).after(Time::from_us(1));
        assert!(requested(&b), "EXTI's request is left");
        b.set(EXTI_RPR1, LINE).after(Time::from_ms(1));
        assert!(!requested(&b));
        assert_eq!(b.after(Time::from_ms(33)).read(EXTI_RPR1), LINE, "the next edge");
    }
}

/// A reset takes the early interrupt back, so that the next is an edge again.
///
/// RM0456 rev 7 section 61.7: EWIF and EWIE reset to 0.
#[test]
fn a_reset_clears_the_iwdgs_early_interrupt() {
    let mut b = early(LINE);
    b.after(Time::from_ms(33));
    assert_eq!((b.read(IWDG_SR), requested(&b)), (EWIF, true));
    b.mcu.reset(Reset::Software).unwrap();
    b.after(Time::from_us(10));
    assert_eq!((b.read(IWDG_SR), requested(&b)), (0, false));
    early_enable(&mut b, LINE);
    assert_eq!(b.after(Time::from_ms(30)).read(EXTI_RPR1), 0);
    assert_eq!(b.after(Time::from_ms(2)).read(EXTI_RPR1), LINE);
}

/// Without EXTI's line, the interrupt waits for the clock of the APB, so that
/// the chip sleeps on, and the watchdog resets it in the end.
///
/// RM0456 rev 7 section 61.6: "When the APB clock is available, the iwdg_it is
/// activated as well."
#[test]
fn the_iwdgs_interrupt_waits_for_the_clock_of_the_apb() {
    let mut b = early(0);
    b.stop(1).after(Time::from_ms(40));
    assert!(b.stopped() && !requested(&b));
    b.press();
    assert!(requested(&b));
    assert_eq!((b.read(IWDG_SR), b.read(EXTI_RPR1)), (EWIF, 1));

    // RL + 1 steps are 512 ms.
    let mut b = early(0);
    b.stop(1).after(Time::from_ms(510));
    assert!(b.stopped());
    b.after(Time::from_ms(5));
    assert_eq!(b.read(RCC + rcc::CSR) >> 29 & 1, 1, "IWDGRSTF");
}

/// GPDMA1 has the clock of the APB run in Stop mode, and with it comes the
/// interrupt, which wakes the chip.
///
/// RM0456 rev 7 section 61.6, as above, and section 10.7.2: the clock is
/// "distributed to all peripherals enabled in the RCC".
#[test]
fn the_iwdgs_interrupt_comes_with_a_clock_for_the_gpdma() {
    for at_early in [false, true] {
        let mut b = early(0);
        gpdma_on_pa0(&mut b, 0x1234_5678, SRAM1 + 0x100);
        b.set(ISER, IWDG_IRQ).stop(1);
        if at_early {
            b.after(Time::from_ms(40));
        }
        b.mcu.drive(b.pa0, Drive::High);
        b.after(Time::from_ms(1));
        assert_eq!(b.read(GPDMA1 + channel::SR) & TCF, TCF);
        assert_eq!(b.stopped(), !at_early);
    }
    // The request stays as the clock stops again, here after a channel
    // without TCIE, and with the vector off.
    let mut b = early(0);
    gpdma_on_pa0(&mut b, 0x1234_5678, SRAM1 + 0x100);
    b.set(GPDMA1 + channel::CR, EN).set(ISER, 0).stop(1).after(Time::from_ms(40));
    b.mcu.drive(b.pa0, Drive::High);
    b.after(Time::from_ms(1));
    assert!(b.stopped() && requested(&b));
}

/// RM0456 rev 7 section 10.7.9: "Wake-up from Stop 3 mode is no longer possible
/// using EXTI interrupt handler".
#[test]
fn stop_3_mode_with_the_iwdgs_early_interrupt_is_refused() {
    let what = "Stop 3 mode with the IWDG's early interrupt on (IWDG_EWCR EWIE)";
    assert_eq!(early(LINE).sleep(3), refusal_of("IWDG", what));
}
