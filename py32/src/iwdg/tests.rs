//! IWDG tests against the PY32F030 Reference Manual V1.6 ("RM"). What the IWDG
//! shares with the STM32C0's is tested there.

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;
use microsim_stm32::iwdg::{PVU, RELOAD, RVU, START, UNLOCK, reg};

use super::*;
use crate::py32f030::{Config, device};
use crate::testing::{Bench, lsi_edge};
use crate::{
    py32f002a, py32f002b, py32f002b_c, py32f003, py32f021, py32f031, py32f032, py32f040, py32f071,
    py32l020,
};

const IWDG: u32 = 0x4000_3000;
/// RCC_CSR's IWDGRSTF: RM section 8.6.19.
const IWDGRSTF: u32 = 1 << 29;
const RCC_CSR: u32 = 0x4002_1060;
const LSION: u32 = 1 << 0;
const LSIRDY: u32 = 1 << 1;

/// RCC_CSR's LSION and LSIRDY 2 ms after power-on with the option IWDG_SW at
/// `sw`, after a write of 0 to the register or not.
fn lsi_flags(chip: &'static Description, sw: u32, clears: bool) -> u32 {
    let mut b = Bench::with(Config::new(chip).option("IWDG_SW", sw), IWDG);
    if clears {
        b.mcu.write(RCC_CSR, Size::Word, 0).unwrap();
    }
    b.mcu.advance_to(Time::from_ms(2)).unwrap();
    b.mcu.read(RCC_CSR, Size::Word).unwrap() & (LSION | LSIRDY)
}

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

/// RM section 8.6.19: LSION "is set by hardware when IWDG is enabled by
/// hardware (via option byte)", and "cleared by software". A software watchdog
/// leaves it. The manuals of the PY32F003, the PY32F002A, the PY32F002B, the
/// PY32F002B-C, the PY32L020, the PY32F021 and the PY32F032 (section 8.7.19)
/// have the same.
#[test]
fn a_hardware_watchdog_sets_lsion_until_firmware_clears_it() {
    let chips = [
        device(),
        py32f003::device(),
        py32f002a::device(),
        py32f002b::device(),
        py32f002b_c::device(),
        py32l020::device(),
        py32f021::device(),
        py32f031::device(),
        py32f032::device(),
    ];
    for chip in chips {
        assert_eq!(lsi_flags(chip, 1, false), 0);
        assert_eq!(lsi_flags(chip, 0, false), LSION | LSIRDY);
        assert_eq!(lsi_flags(chip, 0, true), LSIRDY, "the watchdog has the LSI run");
    }
}

/// PY32F040 Reference Manual V0.2 section 8.5.19: "Hardware enable for analog
/// LSI", at "hardware IWDG enable". It does not have the hardware set LSION,
/// nor has the PY32F07X Reference Manual V0.2.
#[test]
fn a_hardware_watchdog_leaves_lsion_where_the_manual_has_the_analogue_lsi() {
    for chip in [py32f040::device(), py32f071::device()] {
        assert_eq!(lsi_flags(chip, 0, false), LSIRDY);
    }
}

/// The watchdog's reset, or any other, resets LSION (RM section 8.6.19), which
/// the hardware watchdog sets again.
#[test]
fn a_hardware_watchdog_sets_lsion_after_each_reset() {
    let mut b = Bench::with(Config::new(device()).option("IWDG_SW", 0), IWDG);
    b.mcu.write(RCC_CSR, Size::Word, 0).unwrap();
    assert_eq!(b.mcu.read(RCC_CSR, Size::Word).unwrap() & LSION, 0);
    b.resets_at(lsi_edge(0, 4096 * 4));
    b.mcu.advance_to(b.mcu.now() + Time::from_us(10)).unwrap();
    assert_eq!(b.mcu.read(RCC_CSR, Size::Word).unwrap() & (LSION | LSIRDY), LSION | LSIRDY);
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

mod l090;
