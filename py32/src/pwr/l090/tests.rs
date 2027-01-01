//! Tests of the PY32L090's PWR against its Reference Manual (Chinese) V0.2
//! ("RM"), the PY32T090 Reference Manual V0.3 and the PY32L090 Datasheet V1.4
//! ("DS").

use microsim_core::peripheral::Size;
use microsim_core::sim::Time;

use super::*;
use crate::testing::{Bench, RCC_APBENR1};
use crate::{Config, py32l090};

const PWR: u32 = 0x4000_7000;
const PWREN: u32 = 1 << 28;
const RCC_BDCR: u32 = 0x4002_105C;
const BDRST: u32 = 1 << 16;
const SYSCFG_CFGR2: u32 = 0x4001_0004;

pub(super) fn bench() -> Bench {
    Bench::with(Config::new(py32l090::device()), PWR).enable(RCC_APBENR1, PWREN)
}

/// RM sections 5.4.1, 5.4.2 and 5.4.6, and PY32T090 Reference Manual V0.3
/// section 5.4.5: PWR_SR is 0x4200, with VCC_PORF and MR_RDY.
#[test]
fn registers_reset_to_the_manuals_values() {
    let mut b = bench();
    let values = [reg::CR1, reg::CR2, reg::SR, reg::SCR].map(|offset| b.read(offset));
    assert_eq!(values, [0x0200_0000, 0, 0x4200, 0]);
}

/// RM section 6.4.18: RCC_BDCR takes writes while DBP is 1.
#[test]
fn dbp_lets_rcc_bdcr_be_written() {
    let mut b = bench();
    let reset = b.mcu.read(RCC_BDCR, Size::Word).unwrap();
    let bdrst = |b: &mut Bench, value: u32| {
        b.mcu.write(RCC_BDCR, Size::Word, reset | value).unwrap();
        b.mcu.read(RCC_BDCR, Size::Word).unwrap() & BDRST
    };
    assert_eq!(bdrst(&mut b, BDRST), 0);
    b.set(reg::CR1, CR1_RESET | DBP);
    assert_eq!(bdrst(&mut b, BDRST), BDRST);
    b.set(reg::CR1, CR1_RESET);
    assert_eq!(bdrst(&mut b, 0), BDRST);
}

/// RM sections 5.4.1 and 5.4.2: a system reset puts the registers back.
/// PY32T090 Reference Manual V0.3 section 5.4.5: PWR_SR's flags "are only reset
/// by POR".
#[test]
fn a_system_reset_clears_the_control_registers_and_keeps_vcc_porf() {
    let mut b = bench();
    b.set(reg::CR1, CR1_RESET | DBP).set(reg::CR2, 0b011 << 4);
    b.system_reset();
    let mut b = b.enable(RCC_APBENR1, PWREN);
    let values = [reg::CR1, reg::CR2, reg::SR].map(|offset| b.read(offset));
    assert_eq!(values, [0x0200_0000, 0, 0x4200]);
}

/// RM sections 5.4.7 to 5.4.14: the bits of PWR_PUCRx and PWR_PDCRx, without
/// the pins of SWD and of the backup domain on port A. PU13 of port D is 1
/// after reset. PWRRST resets them, and section 5.4.3 does not say so of
/// PWR_CR3.
#[test]
fn the_pulls_have_the_manuals_bits() {
    let mut b = bench();
    let bits = [0x3E2F, 0x3E1F, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0x3FFF, 0x3FFF];
    for (offset, bits) in (reg::PUCRA..).step_by(4).zip(bits) {
        assert_eq!(b.read(offset), if offset == reg::PUCRD { 1 << 13 } else { 0 });
        assert_eq!(b.set(offset, bits).read(offset), bits, "{offset:#x}");
        assert!(bits == 0xFFFF || b.refused(offset, 1 << 14).contains("a reserved bit"));
    }
    b.set(reg::CR3, APC);
    b.system_reset();
    let mut b = b.enable(RCC_APBENR1, PWREN);
    assert_eq!((b.read(reg::PUCRA), b.read(reg::CR3)), (0x3E2F, APC));
    for value in [PWREN, 0] {
        b.mcu.write(0x4002_102C, Size::Word, value).unwrap();
    }
    let values = [reg::PUCRA, reg::PUCRD, reg::CR3].map(|offset| b.read(offset));
    assert_eq!(values, [0, 1 << 13, APC]);
}

/// RM section 5.4.6: CVCCPORF, bit 14, clears VCC_PORF by a 1. It stays clear
/// through a system reset and RCC's PWRRST.
#[test]
fn firmware_clears_vcc_porf() {
    let mut b = bench();
    b.set(reg::SCR, 0x31FF);
    assert_eq!(b.read(reg::SR), 0x4200);
    b.set(reg::SCR, 1 << 14);
    assert_eq!((b.read(reg::SR), b.read(reg::SCR)), (0x200, 0));
    // RCC_APBRSTR1's PWRRST.
    for value in [PWREN, 0] {
        b.mcu.write(0x4002_102C, Size::Word, value).unwrap();
    }
    assert_eq!(b.read(reg::SR), 0x200);
    b.system_reset();
    let mut b = b.enable(RCC_APBENR1, PWREN);
    assert_eq!(b.read(reg::SR), 0x200);
}

/// RM sections 5.4.2 and 5.4.5: PVDO, bit 16, is 1 while VCC is below the
/// threshold of PVDT. DS table 5-6: VPVD7 is 4.2 V for a rising VCC.
#[test]
fn the_voltage_detector_shows_a_low_supply() {
    let mut b = bench();
    for (volts, low) in [(4.5, 0), (3.9, 1 << 16), (4.5, 0)] {
        b.mcu.volts_set(volts);
        b.set(reg::CR2, 0b111 << 4 | 1);
        let later = b.mcu.now() + Time::from_ms(1);
        b.mcu.advance_to(later).unwrap();
        assert_eq!(b.read(reg::SR), 0x4200 | low, "{volts} V");
    }
}

/// RM section 8.1.2: with PVDL set, PVDE and PVDT take no writes, until a
/// system reset.
#[test]
fn pvdl_locks_the_voltage_detector() {
    let mut b = bench().enable(0x4002_1040, 1); // RCC_APBENR2: SYSCFG
    b.set(reg::CR2, 0b011 << 4 | 1);
    b.mcu.write(SYSCFG_CFGR2, Size::Word, 1 << 2).unwrap();
    b.set(reg::CR2, 0);
    assert_eq!(b.read(reg::CR2), 0b011 << 4 | 1);
    b.system_reset();
    let mut b = b.enable(RCC_APBENR1, PWREN);
    assert_eq!(b.set(reg::CR2, 1).read(reg::CR2), 1);
}

/// What the model does not have is refused by name.
#[test]
fn what_is_not_modelled_is_refused() {
    let mut b = bench();
    for (offset, value, what) in [
        (reg::CR1, CR1_RESET | 0b111, "a reserved value of PWR_CR1's LPMS"),
        (reg::CR1, CR1_RESET | 0b11 << 9, "VR_MODE"),
        (reg::CR1, CR1_RESET | 0b01 << 16, "MR_VSEL"),
        (reg::CR1, CR1_RESET | 0b11 << 18, "LPR_VSEL"),
        (reg::CR1, CR1_RESET | 0b11 << 20, "DLPR_VSEL"),
        (reg::CR1, CR1_RESET | 1 << 3, "a reserved bit of PWR_CR1"),
        (reg::CR2, 1 << 2, "a reserved bit of PWR_CR2"),
        (reg::SCR, 1 << 9, "a reserved bit of PWR_SCR"),
        (reg::CR3, 1 << 11, "a reserved bit of PWR_CR3"),
        (reg::CR4, 0b10, "a reserved bit or value of PWR_CR4"),
        (reg::PUCRA, 1 << 6, "a reserved bit of a PWR_PUCRx"),
    ] {
        let text = b.refused(offset, value);
        assert!(text.contains(what), "{value:#x}: {text}");
    }
    let text = Bench::with(Config::new(py32l090::device()), PWR).unreadable(reg::CR1);
    assert!(text.contains("PWR with its clock disabled"), "{text}");
}
