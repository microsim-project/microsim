//! Tests of the PY32L090's IWDG against its Reference Manual (Chinese) V0.2
//! ("RM").

use microsim_core::sim::net::Level;
use microsim_stm32::iwdg::{ICR, IER, IF, IVU};

use super::*;
use crate::pwr::l090::testing::{Asleep, EXTI, PWR, bench as asleep, on};
use crate::py32l090;

/// RM section 10.1.3, and EXTI's line: section 10.2.4.3.
const IRQ: u32 = 0;
const LINE: u32 = 1 << 29;
/// PWR_CR1's LPMS for Standby mode: RM section 5.4.1.
const STANDBY: u32 = 0b101;

/// The watchdog, started at cycle 100, with IWDG_RLR and IWDG_ICNTR at `rlr`
/// and `icntr`, and then reloaded, at the cycle that this gives too.
fn started(rlr: u32, icntr: u32) -> (Bench, u64) {
    let mut b = Bench::with(Config::new(py32l090::device()), IWDG);
    b.at(100).set(reg::KR, START).set(reg::KR, UNLOCK);
    b.set(reg::RLR, rlr).set(reg::ICNTR, icntr);
    assert_eq!(b.read(reg::SR), RVU | IVU);
    // Five steps of 4 of the LSI's periods.
    let updated = lsi_edge(100, 30);
    assert_eq!(b.at(updated).read(reg::SR), 0);
    assert_eq!((b.read(reg::RLR), b.read(reg::ICNTR)), (rlr, icntr));
    (b, updated)
}

/// The cycle of the LSI's edge `k` after the one at or before `from`, which is
/// that of `lsi_edge(100, 30)`.
fn edge(k: u64) -> u64 {
    lsi_edge(100, 30 + k)
}

/// RM sections 25.3.1, 25.4.5 and 25.4.6: with IER set, the counter requests
/// the interrupt at IWDG_ICNTR, and goes on from IWDG_RLR instead of resetting
/// the chip. ICR clears IF.
#[test]
fn with_ier_the_counter_interrupts_at_icntr_and_reloads() {
    let (mut b, _) = started(20, 5);
    b.set(reg::ICR, IER | ICR).set(reg::KR, RELOAD);
    assert_eq!(b.read(reg::ICR), IER);
    // The reload is at the next edge, and 15 steps of 4 periods follow.
    for round in 1..=3 {
        let at = edge(1 + 60 * round);
        assert_eq!((b.at(at - 1).read(reg::SR), b.requests(IRQ)), (0, false), "round {round}");
        assert_eq!(b.at(at).read(reg::SR), IF, "round {round}");
        assert!(b.at(at + 1).requests(IRQ));
        b.set(reg::ICR, IER | ICR);
        assert_eq!((b.read(reg::SR), b.requests(IRQ)), (0, false));
    }
}

/// RM section 25.4.6: without IER the counter resets the chip, whatever
/// IWDG_ICNTR is.
#[test]
fn without_ier_the_counter_resets_the_chip() {
    let (mut b, _) = started(20, 5);
    b.set(reg::KR, RELOAD);
    assert_eq!(b.resets_at(edge(1 + 21 * 4)), IWDGRSTF);
}

/// RM section 25.3.2: IWDG_ICNTR takes writes only after 0x5555. IWDG_ICR
/// always does.
#[test]
fn icntr_is_protected() {
    let (mut b, _) = started(20, 5);
    b.set(reg::KR, RELOAD).set(reg::ICNTR, 9).set(reg::ICR, IER);
    assert_eq!((b.read(reg::SR), b.read(reg::ICR)), (0, IER));
    assert_eq!(b.read(reg::ICNTR), 5);
    b.set(reg::KR, UNLOCK);
    assert!(b.refused(reg::ICNTR, 0x1000).contains("reserved bit of IWDG_ICNTR"));
    assert!(started(20, 5).0.refused(reg::ICR, 1 << 2).contains("reserved bit of IWDG_ICR"));
}

/// The manual does not say what a counter below IWDG_ICNTR does with IER set.
#[test]
fn a_counter_that_starts_at_icntr_is_a_fault_at_its_end() {
    let (mut b, _) = started(5, 5);
    b.set(reg::ICR, IER).set(reg::KR, RELOAD).at(edge(24));
    let fault = b.mcu.advance_to(b.mcu.time_of_cycle(edge(26))).unwrap_err();
    assert!(fault.to_string().contains("not above IWDG_ICNTR"), "{fault}");
}

/// RM section 25.3.1: the option IWDG_SW at 0 starts it at reset.
#[test]
fn the_option_starts_the_watchdog() {
    let config = Config::new(py32l090::device()).option("IWDG_SW", 0);
    let mut b = Bench::with(config, IWDG);
    assert_eq!(b.resets_at(lsi_edge(0, 4096 * 4)), IWDGRSTF);
}

/// The chip with the watchdog started to run out after `ms`, or to interrupt
/// then.
fn running(config: Config, ms: u32, interrupts: bool) -> Asleep {
    let mut b = on(config);
    let icntr = if interrupts { 10 } else { 0 };
    b.set(IWDG + reg::KR, START).set(IWDG + reg::KR, UNLOCK);
    b.set(IWDG + reg::RLR, ms * 8 + icntr).set(IWDG + reg::ICNTR, icntr);
    b.after(Time::from_ms(1)).set(IWDG + reg::ICR, u32::from(interrupts));
    b.modify(EXTI + 0x18, 0, LINE).set(IWDG + reg::KR, RELOAD);
    b
}

/// RM section 10.2.4.3 and table 5-3: the interrupt wakes the chip from the
/// Stop modes through line 29.
#[test]
fn the_interrupt_wakes_the_chip_from_every_stop_mode() {
    for mode in 1..=4 {
        let mut b = running(Config::new(py32l090::device()), 5, true);
        b.cr1(0, mode).sleep().after(Time::from_ms(4));
        assert_eq!(b.level("PB5"), Level::Low, "Stop {}", mode - 1);
        b.after(Time::from_ms(2));
        assert_eq!(b.level("PB5"), Level::High, "Stop {}", mode - 1);
        assert_eq!(b.read(IWDG + reg::SR), IF);
    }
    let mut b = running(Config::new(py32l090::device()), 5, true);
    b.modify(EXTI + 0x18, LINE, 0).modify(EXTI + 0x1C, LINE, 0).cr1(0, 1);
    assert!(b.refused().contains("line of EXTI masked"));
    let mut b = running(Config::new(py32l090::device()), 5, true);
    assert!(b.cr1(0, STANDBY).refused().contains("Standby mode with IER"));
}

/// RM sections 4.9.7 and 25.3.4: in Stop mode the watchdog resets the chip, or
/// stands still with the option IWDG_STOP at 0.
#[test]
fn the_option_iwdg_stop_freezes_the_counter_in_stop_mode() {
    for (option, flag) in [(1, IWDGRSTF), (0, 0)] {
        let config = Config::new(py32l090::device()).option("IWDG_STOP", option);
        let mut b = running(config, 5, false);
        b.cr1(0, 1).sleep().after(Time::from_ms(10));
        assert_eq!(b.read(RCC_CSR) & IWDGRSTF, flag, "IWDG_STOP {option}");
    }
}

/// RM table 5-3 and section 5.4.5: the reset by the watchdog ends Standby mode,
/// which IWDGRST_WUF and SBF tell, whatever the option IWDG_STOP is.
#[test]
fn the_watchdog_wakes_the_chip_from_standby_mode() {
    for option in [0, 1] {
        let config = Config::new(py32l090::device()).option("IWDG_STOP", option);
        let mut b = running(config, 5, false);
        b.cr1(0, STANDBY).sleep().after(Time::from_ms(4));
        assert_eq!(b.level("PB5"), Level::Floating);
        b.after(Time::from_ms(2));
        assert_eq!(b.level("PB5"), Level::High);
        b.modify(crate::testing::RCC_APBENR1, 0, 1 << 28);
        // IWDGRST_WUF and SBF.
        assert_eq!(b.read(PWR + 0x10) & (1 << 12 | 0x1FF), 1 << 12 | 1 << 8);
    }
}

/// RM section 6.4.18: IWDGSEL has the LSE clock the watchdog, which has no
/// model.
#[test]
fn the_lse_as_the_watchdogs_clock_is_refused() {
    let mut b = asleep();
    b.cr1(0, 1 << 8);
    let fault = b.mcu.write(0x4002_105C, Size::Word, 0x0200_2800 | 1 << 30).unwrap_err();
    assert!(fault.to_string().contains("IWDGSEL"), "{fault}");
}
