//! Tests of the PY32L090's low-power run mode and of its regulator's voltages
//! against its Reference Manual (Chinese) V0.2 ("RM") and Datasheet V1.4
//! ("DS"), on a whole chip.

use microsim_core::sim::Stop;

use super::tests::bench;
use super::*;
use crate::testing::{Bench, RCC_APBENR1};

const RCC_CR: u32 = 0x4002_1000;
const RCC_CFGR: u32 = 0x4002_1008;
/// RCC_CR: section 6.4.1.
const MSION: u32 = 1 << 7;
const HSION: u32 = 1 << 8;
/// RCC_CFGR's SW: section 6.4.3.
const SW_HSI: u32 = 0b000;
const SW_MSI: u32 = 0b101;
/// PWR_CR1's VR_MODE: section 5.4.1.
const LPR: u32 = 0b01 << 9;
const DLPR: u32 = 0b10 << 9;

fn write(b: &mut Bench, address: u32, value: u32) {
    b.mcu.write(address, Size::Word, value).unwrap();
}

fn refused(b: &mut Bench, address: u32, value: u32) -> String {
    b.mcu.write(address, Size::Word, value).unwrap_err().to_string()
}

fn later(b: &mut Bench, time: Time) {
    let end = b.mcu.now() + time;
    assert_eq!(b.mcu.advance_to(end), Ok(Stop::Deadline));
}

/// A chip that runs on the MSI.
fn on_msi() -> Bench {
    let mut b = bench();
    write(&mut b, RCC_CR, HSION | MSION);
    later(&mut b, Time::from_us(10));
    write(&mut b, RCC_CFGR, SW_MSI);
    assert_eq!(b.mcu.chip.clock().hz(), 2_000_000);
    b
}

/// The same in low-power run mode, on the low-power regulator, as Puya's HAL
/// goes into it.
fn running() -> Bench {
    let mut b = on_msi();
    b.set(reg::CR1, CR1_RESET | LPMS_LPRUN).set(reg::CR1, CR1_RESET | LPMS_LPRUN | LPR);
    b
}

/// RM table 5-4: low-power run mode is LPMS at 110, with VR_MODE for the
/// low-power or the main regulator. Section 5.4.5: MR_RDY, bit 9, is 0 on
/// another regulator than the main one, and LPRUN_RUN_SWF, bit 11, 0 in the
/// mode.
#[test]
fn low_power_run_mode_works_with_either_regulator() {
    let mut b = on_msi();
    for (step, flags) in [(LPMS_LPRUN, MR_RDY), (LPMS_LPRUN | LPR, 0)] {
        b.set(reg::CR1, CR1_RESET | step);
        assert_eq!((b.read(reg::CR1), b.read(reg::SR)), (CR1_RESET | step, VCC_PORF | flags));
    }
}

/// RM section 5.3.1.1: the system clock is MSISYS, at 2 MHz at most.
#[test]
fn low_power_run_mode_needs_the_msi() {
    for step in [LPMS_LPRUN, LPR] {
        let text = bench().refused(reg::CR1, CR1_RESET | step);
        assert!(text.contains("another system clock than the MSI"), "{text}");
    }
    let mut b = running();
    let text = refused(&mut b, RCC_CFGR, SW_HSI);
    assert!(text.contains("another system clock than the MSI"), "{text}");
    // MSIDIV at 4.
    write(&mut b, RCC_CR, HSION | MSION | 0b010);
    assert_eq!(b.mcu.chip.clock().hz(), 500_000);
}

/// RM table 5-4, note 4: VR_MODE, then LPMS, then the wait for MR_RDY and
/// LPRUN_RUN_SWF, and then another clock. DS table 5-17: tWULPRUN is 5 us.
#[test]
fn the_chip_leaves_low_power_run_mode_once_both_flags_are_set() {
    let mut b = running();
    b.set(reg::CR1, CR1_RESET | LPMS_LPRUN);
    later(&mut b, Time::from_us(1));
    b.set(reg::CR1, CR1_RESET);
    assert_eq!(b.read(reg::SR), VCC_PORF);
    later(&mut b, Time::from_ns(4_500));
    assert_eq!(b.read(reg::SR), VCC_PORF | MR_RDY);
    let text = refused(&mut b, RCC_CFGR, SW_HSI);
    assert!(text.contains("LPRUN_RUN_SWF"), "{text}");
    later(&mut b, Time::from_us(1));
    assert_eq!(b.read(reg::SR), VCC_PORF | MR_RDY | LPRUN_RUN_SWF);
    write(&mut b, RCC_CFGR, SW_HSI);
    assert_eq!(b.mcu.chip.clock().hz(), 8_000_000);
}

/// RM table 5-4: to leave the mode, VR_MODE comes before LPMS.
#[test]
fn leaving_before_the_main_regulator_is_selected_is_refused() {
    let text = running().refused(reg::CR1, CR1_RESET | LPR);
    assert!(text.contains("without the main regulator"), "{text}");
}

/// RM section 5.4.1: VR_MODE selects the deep low-power regulator for the Stop
/// modes and Standby mode, and firmware does so at any clock. Without one of
/// them, RM table 5-4 has no such regulator.
#[test]
fn the_deep_low_power_regulator_is_for_deep_sleep_alone() {
    for mode in 0b001..=0b101 {
        let mut b = bench();
        for regulator in [LPR, DLPR] {
            b.set(reg::CR1, CR1_RESET | mode | regulator);
            assert_eq!(b.read(reg::SR) & MR_RDY, 0);
        }
    }
    for (mut b, mode) in [(bench(), LPMS_RUN), (on_msi(), LPMS_LPRUN)] {
        let text = b.refused(reg::CR1, CR1_RESET | mode | DLPR);
        assert!(text.contains("the deep low-power regulator in run mode"), "{text}");
    }
}

/// AN1112 V1.1 section 2: in low-power run mode, a chip may be reset by NRST
/// and the independent watchdog alone.
#[test]
fn a_software_reset_in_low_power_run_mode_is_refused() {
    let mut b = running();
    let result = b.mcu.reset(Reset::Software).map(|_| ());
    let end = b.mcu.now() + Time::from_ms(1);
    let fault = result.and_then(|()| b.mcu.advance_to(end).map(|_| ())).unwrap_err().to_string();
    assert!(fault.contains("a reset by software"), "{fault}");
    let mut b = running();
    b.mcu.reset(Reset::External).unwrap();
    later(&mut b, Time::from_ms(1));
    let mut b = b.enable(RCC_APBENR1, 1 << 28);
    assert_eq!((b.read(reg::CR1), b.mcu.chip.clock().hz()), (CR1_RESET, 8_000_000));
}

/// RM section 5.4.1: MR_VSEL at 10 supports up to 8 MHz. Section 5.1.2: a
/// faster clock has to wait 3 us after the higher voltage is selected.
#[test]
fn the_low_voltage_takes_a_system_clock_of_up_to_8_mhz() {
    // RCC_ICSCR's HSI_FS at 010, 16 MHz, with the trim as it is.
    let faster = |b: &mut Bench| {
        let icscr = b.mcu.read(0x4002_1004, Size::Word).unwrap();
        b.mcu.write(0x4002_1004, Size::Word, icscr | 0b010 << 13).map_err(|f| f.to_string())
    };
    let mut b = bench();
    b.set(reg::CR1, CR1_RESET | MR_VSEL_LOW);
    let text = faster(&mut b).unwrap_err();
    assert!(text.contains("above 8 MHz"), "{text}");
    b.set(reg::CR1, CR1_RESET);
    later(&mut b, Time::from_us(2));
    assert!(faster(&mut b).is_err());
    later(&mut b, Time::from_us(1));
    assert_eq!(faster(&mut b), Ok(()));
    let text = b.refused(reg::CR1, CR1_RESET | MR_VSEL_LOW);
    assert!(text.contains("above 8 MHz"), "{text}");
    // HPRE does not make SYSCLK slower.
    write(&mut b, RCC_CFGR, 0b1001 << 8);
    assert!(b.refused(reg::CR1, CR1_RESET | MR_VSEL_LOW).contains("above 8 MHz"));
}
