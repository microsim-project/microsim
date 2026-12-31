//! WWDG tests against the CH32V003 Reference Manual V1.9 ("RM"), on a whole
//! chip whose core runs a loop.
//!
//! HCLK is at the 8 MHz after a reset, so that with WDGTB at 0 a step of the
//! counter takes 512 us. What the WWDG shares with the STM32s' is tested there.

use microsim_core::sim::Time;
use microsim_stm32::wwdg::*;

use crate::ch32v003::Standalone;
use crate::testing::*;

const WWDG: u32 = 0x4000_2C00;
const CTLR: u32 = WWDG;
const CFGR: u32 = WWDG + 0x04;
const STATR: u32 = WWDG + 0x08;
const RCC_APB1PRSTR: u32 = 0x4002_1010;
const RCC_APB1PCENR: u32 = 0x4002_101C;
const RCC_RSTSCKR: u32 = 0x4002_1024;
/// WWDGEN and WWDGRST: RM sections 3.4.8 and 3.4.5.
const WWDG_BIT: u32 = 1 << 11;
const WWDGRSTF: u32 = 1 << 30;

const STEP: Time = Time::from_us(512);
const MARGIN: Time = Time::from_us(5);

/// A chip that has just turned on the WWDG's clock.
fn wwdg() -> Standalone {
    let mut mcu = chip();
    set(&mut mcu, RCC_APB1PCENR, WWDG_BIT);
    mcu
}

fn was_reset(mcu: &mut Standalone) -> bool {
    read(mcu, RCC_RSTSCKR) & WWDGRSTF != 0
}

/// The watchdog resets the chip `time` from now, and sets WWDGRSTF.
#[track_caller]
fn resets_after(mcu: &mut Standalone, time: Time) {
    wait(mcu, time - MARGIN);
    assert!(!was_reset(mcu), "too early");
    wait(mcu, MARGIN + MARGIN);
    assert!(was_reset(mcu), "too late");
}

/// RM table 5-1.
#[test]
fn registers_read_their_reset_values() {
    let mut mcu = wwdg();
    assert_eq!([CTLR, CFGR, STATR].map(|register| read(&mut mcu, register)), [0x7F, 0x7F, 0]);
}

/// RM figure 5-2: the timeout is THCLK × 4096 × 2^WDGTB × (T\[5:0\] + 1).
#[test]
fn the_timeout_follows_the_formula() {
    for wdgtb in 0..4 {
        for t in [0x7F, 0x43] {
            let mut mcu = wwdg();
            set(&mut mcu, CFGR, wdgtb << 7 | 0x7F);
            set(&mut mcu, CTLR, WDGA | t);
            resets_after(&mut mcu, STEP * (u64::from(t & 0x3F) + 1) * (1 << wdgtb));
        }
    }
}

/// RM section 5.2.1: "the counter keeps cycling downcount regardless of whether
/// the watchdog function is on or not".
#[test]
fn the_counter_runs_while_the_watchdog_is_off() {
    let mut mcu = wwdg();
    wait(&mut mcu, STEP * 70 + MARGIN);
    assert_eq!(read(&mut mcu, CTLR), 0x7F - 70);
    assert!(!was_reset(&mut mcu));
}

/// RM section 5.2.1: feeding above the window resets the chip, and feeding in
/// it does not.
#[test]
fn feeding_the_watchdog_above_the_window_resets_the_chip() {
    for (steps, resets) in [(0x7F - 0x51, true), (0x7F - 0x50, false)] {
        let mut mcu = wwdg();
        set(&mut mcu, CFGR, 0x50);
        set(&mut mcu, CTLR, WDGA | 0x7F);
        wait(&mut mcu, STEP * steps + MARGIN);
        set(&mut mcu, CTLR, WDGA | 0x7F);
        wait(&mut mcu, MARGIN);
        assert_eq!(was_reset(&mut mcu), resets, "{steps}");
    }
}

/// RM section 5.2.1: "The application can write T6-bit to 0 by software to
/// achieve system Reset".
#[test]
fn clearing_t6_resets_the_chip() {
    let mut mcu = wwdg();
    set(&mut mcu, CTLR, WDGA | 0x3F);
    wait(&mut mcu, MARGIN);
    assert!(was_reset(&mut mcu));
}

/// RM section 5.2.1: at 0x40 EWIF is set, one step before the reset, also
/// without EWI (section 5.3.3). With EWI the interrupt is requested, which is
/// number 16 in table 6-1. EWIF is cleared by writing 0.
#[test]
fn the_early_wakeup_comes_one_step_before_the_reset() {
    for ewi in [0, EWI] {
        let mut mcu = wwdg();
        set(&mut mcu, CFGR, ewi | 0x7F);
        set(&mut mcu, CTLR, WDGA | 0x42);
        let requested = |mcu: &Standalone| {
            let requests = mcu.chip.io.interrupts(mcu.cycles());
            requests.low() >> 16 & 1 != 0
        };
        wait(&mut mcu, STEP * 2 - MARGIN);
        assert_eq!((read(&mut mcu, STATR), requested(&mcu)), (0, false));
        wait(&mut mcu, MARGIN * 2);
        assert_eq!((read(&mut mcu, STATR), requested(&mcu)), (EWIF, ewi != 0));
        set(&mut mcu, STATR, 0);
        assert_eq!((read(&mut mcu, STATR), requested(&mcu)), (0, false));
        resets_after(&mut mcu, STEP - MARGIN);
    }
}

/// RM section 5.2.1: RCC_APB1PRSTR resets the WWDG, "which is equivalent to the
/// role of reset", and stops the watchdog.
#[test]
fn a_reset_of_the_wwdg_alone_stops_the_watchdog() {
    let mut mcu = wwdg();
    set(&mut mcu, CFGR, EWI | 0b11 << 7 | 0x50);
    set(&mut mcu, CTLR, WDGA | 0x41);
    wait(&mut mcu, STEP);
    set(&mut mcu, RCC_APB1PRSTR, WWDG_BIT);
    set(&mut mcu, RCC_APB1PRSTR, 0);
    // The prescaler and the counter start again with the reset.
    wait(&mut mcu, STEP * 100 + MARGIN);
    assert!(!was_reset(&mut mcu));
    let values = [CTLR, CFGR, STATR].map(|register| read(&mut mcu, register));
    assert_eq!(values, [0x7F - 100, 0x7F, 0]);
}

/// The clock may stop once the WWDG is reset, as WCH's `WWDG_DeInit` leaves it.
/// Before, the model refuses it.
#[test]
fn the_clock_of_the_wwdg_stops_only_after_its_reset() {
    let mut mcu = wwdg();
    set(&mut mcu, CTLR, WDGA | 0x7F);
    refused(&mut mcu, RCC_APB1PCENR, 0, "stopping the clock");
    set(&mut mcu, RCC_APB1PRSTR, WWDG_BIT);
    set(&mut mcu, RCC_APB1PRSTR, 0);
    set(&mut mcu, RCC_APB1PCENR, 0);
    wait(&mut mcu, STEP * 100);
    assert!(!was_reset(&mut mcu));
}
