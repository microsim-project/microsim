//! IWDG tests against the PY32F030 Reference Manual V1.6 ("RM"). What the IWDG
//! shares with the STM32C0's is tested there.

use microsim_stm32::iwdg::{PVU, RELOAD, RVU, START, UNLOCK, reg};

use super::*;
use crate::py32f030::{Config, device};
use crate::testing::{Bench, lsi_edge};

const IWDG: u32 = 0x4000_3000;
/// RCC_CSR's IWDGRSTF: RM section 8.6.19.
const IWDGRSTF: u32 = 1 << 29;

/// RM section 22.3.1: "the counter starts counting down from the reset value of
/// 0xFFF. When it reaches the end of count value (0x000) a reset signal is
/// generated". PR is /4 after reset (section 22.4.2). Section 7.1.3: "the reset
/// generated inside the chip is not output on the NRST pin", so only IWDGRSTF
/// shows.
#[test]
fn the_watchdog_resets_the_chip_after_4096_steps_of_4_lsi_periods() {
    let mut b = Bench::new(IWDG);
    b.at(100).set(reg::KR, START);
    assert_eq!(b.resets_at(lsi_edge(100, 4096 * 4)), IWDGRSTF);
}

/// RM section 22.3.2: with the "Hardware watchdog" option "the watchdog is
/// automatically enabled at power-on". Section 4.8.6: IWDG_SW 0 is "Hardware
/// watchdog".
#[test]
fn a_hardware_watchdog_runs_from_reset() {
    let mut b = Bench::with(Config::new(device()).option("IWDG_SW", 0), IWDG);
    assert_eq!(b.resets_at(lsi_edge(0, 4096 * 4)), IWDGRSTF);
}

/// What Puya's HAL_IWDG_Init does: start, unlock, set IWDG_PR and IWDG_RLR,
/// wait for IWDG_SR and reload. RM sections 22.4.1 to 22.4.4: PR 1 is /8, and
/// 0xAAAA loads the counter from IWDG_RLR.
#[test]
fn the_watchdog_counts_from_the_reload_value_with_the_new_prescaler() {
    let mut b = Bench::new(IWDG);
    b.at(100).set(reg::KR, START).set(reg::KR, UNLOCK).set(reg::PR, 1).set(reg::RLR, 9);
    assert_eq!(b.read(reg::SR), PVU | RVU);
    let reload = lsi_edge(100, 1000);
    assert_eq!(b.at(reload).read(reg::SR), 0);
    b.set(reg::KR, RELOAD);
    // The counter reloads at the next edge, 1001.
    b.resets_at(lsi_edge(100, 1001 + 10 * 8));
}

/// RM section 22.4 has no IWDG_WINR, which the STM32's IWDG has at 0x10, and
/// Puya's SVD too.
#[test]
fn there_is_no_window() {
    let mut b = Bench::new(IWDG);
    b.at(100).set(reg::KR, START).set(reg::KR, UNLOCK);
    assert!(b.refused(reg::WINR, 0xFFF).contains("IWDG"));
    assert!(b.unreadable(reg::WINR).contains("IWDG"));
    assert!(REGISTERS.iter().all(|register| register.name != "WINR"));
}
