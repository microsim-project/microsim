//! Tests of the PY32F032's PWR against its Reference Manual (Chinese) V0.3
//! ("RM") and its Datasheet V0.11 ("DS").

use super::*;
use crate::testing::{Bench, RCC_APBENR1};
use crate::{Config, py32f032};

const PWR: u32 = 0x4000_7000;
const PWREN: u32 = 1 << 28;

fn bench() -> Bench {
    Bench::with(Config::new(py32f032::device()), PWR).enable(RCC_APBENR1, PWREN)
}

/// RM sections 6.4.1 to 6.4.3: the reset values. MR_RDY, bit 9 of PWR_SR, is 1
/// as the main regulator runs.
#[test]
fn registers_reset_to_the_manuals_values() {
    let mut b = bench();
    let values = [reg::CR1, reg::CR2, reg::F032_SR].map(|offset| b.read(offset));
    assert_eq!(values, [0x0201_0000, 0x0000_0500, 1 << 9]);
}

/// RM sections 6.4.1 and 6.4.2: "reset by" a power reset and a system reset.
#[test]
fn a_system_reset_clears_the_registers() {
    let mut b = bench();
    b.set(reg::CR1, F032_CR1_RESET | DBP | VR_MODE_DLPR).set(reg::CR2, 0);
    b.system_reset();
    let mut b = b.enable(RCC_APBENR1, PWREN);
    assert_eq!((b.read(reg::CR1), b.read(reg::CR2)), (0x0201_0000, 0x0000_0500));
}

/// RM section 6.4.3: MR_RDY is the main regulator's flag. Section 6.4.1:
/// VR_MODE at 00 selects it, and at 10 the deep low-power one.
#[test]
fn mr_rdy_shows_whether_vr_mode_selects_the_main_regulator() {
    let mut b = bench();
    b.set(reg::CR1, F032_CR1_RESET | VR_MODE_DLPR);
    assert_eq!(b.read(reg::F032_SR), 0);
    b.set(reg::CR1, F032_CR1_RESET);
    assert_eq!(b.read(reg::F032_SR), 1 << 9);
}

/// RM section 6.4.1: FLS_SLPTIME, LPR_VSEL, DLPR_VSEL and HSION_CTRL.
#[test]
fn the_settings_for_stop_mode_read_back() {
    let mut b = bench();
    for value in [0b11 << 12, 0b10 << 18, 0b01 << 20 | 0b10 << 9, 0b10 << 20] {
        b.set(reg::CR1, F032_CR1_RESET ^ value);
        assert_eq!(b.read(reg::CR1), F032_CR1_RESET ^ value);
    }
    b.set(reg::CR1, F032_CR1_RESET & !(1 << 25));
    assert_eq!(b.read(reg::CR1), 0x0001_0000);
}

/// RM sections 6.4.1 and 6.4.2: what is reserved, and what the model does not
/// have.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = bench();
    for (offset, value, what) in [
        (reg::CR1, F032_CR1_RESET | 1, "low-power run mode"),
        (reg::CR1, F032_CR1_RESET | 2, "a reserved value of PWR_CR1's LPMS"),
        (reg::CR1, F032_CR1_RESET | 0b01 << 9, "the low-power regulator"),
        (reg::CR1, F032_CR1_RESET | 0b11 << 9, "a reserved value of PWR_CR1's VR_MODE"),
        (reg::CR1, F032_CR1_RESET | 0b11 << 18, "LPR_VSEL"),
        (reg::CR1, F032_CR1_RESET | 0b11 << 20, "DLPR_VSEL"),
        (reg::CR1, F032_CR1_RESET ^ 0b11 << 16, "MR_VSEL"),
        (reg::CR1, F032_CR1_RESET | 1 << 24, "FLSSLP_CTRL"),
        (reg::CR1, F032_CR1_RESET | 1 << 4, "a reserved bit of PWR_CR1"),
        (reg::CR2, 1 << 2, "a reserved bit of PWR_CR2"),
        (reg::CR2, 0b111 << 9, "FLT_TIME"),
    ] {
        let text = b.refused(offset, value);
        assert!(text.contains(what), "{value:#x}: {text}");
    }
    assert!(b.unreadable(reg::SR).contains("PWR"), "the PY32F030's PWR_SR");
}

/// RM section 6.4.2: PVDE is bit 0, PVDT bits 6 to 4, and PVD_OUT_SEL, bit 7,
/// has the output pass the filter. Section 6.4.3: PVDO, bit 16, is 1 while VCC
/// is below the threshold. DS table 5-15: at 111 that is 3.21 V.
#[test]
fn the_voltage_detector_shows_a_low_supply_in_bit_16() {
    let mut b = bench();
    b.mcu.volts_set(3.6);
    b.set(reg::CR2, 0b111 << 4 | 1);
    let later = b.mcu.now() + Time::from_ms(1);
    b.mcu.advance_to(later).unwrap();
    assert_eq!(b.read(reg::F032_SR), 1 << 9);
    b.mcu.volts_set(2.9);
    let later = b.mcu.now() + Time::from_ms(1);
    b.mcu.advance_to(later).unwrap();
    assert_eq!(b.read(reg::F032_SR), 1 << 16 | 1 << 9);
}

/// RM section 6.4.2: PVDT changes only with PVDE at 0. The model takes the same
/// of the filter's setup.
#[test]
fn the_detectors_setup_is_refused_a_change_while_it_is_on() {
    let mut b = bench();
    b.set(reg::CR2, 0b010 << 4 | 1);
    assert!(b.refused(reg::CR2, 0b011 << 4 | 1).contains("PVDT"));
    assert!(b.refused(reg::CR2, 0b010 << 4 | 1 | 1 << 7).contains("filter"));
    b.set(reg::CR2, 0b010 << 4).set(reg::CR2, 0b011 << 4 | 1 << 7).set(reg::CR2, 0b011 << 4 | 1);
}
