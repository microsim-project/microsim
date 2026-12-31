//! The clocks of an ATtiny1614. Section numbers are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::sim::Time;

use crate::xt::testing::{Bench, assert_fault};

const MCLKCTRLA: u32 = 0x60;
const MCLKCTRLB: u32 = 0x61;
const MCLKLOCK: u32 = 0x62;
const MCLKSTATUS: u32 = 0x63;
const OSC20MCTRLA: u32 = 0x70;
const OSC20MCALIBA: u32 = 0x71;
const OSC32KCTRLA: u32 = 0x78;
const XOSC32KCTRLA: u32 = 0x7C;

/// A chip that never idles.
fn chip() -> Bench {
    Bench::new(avr_asm!(mcu = "attiny1614", "loop: sts 0x3800, r0\n rjmp loop"))
}

fn hz(mcu: &Bench) -> u64 {
    mcu.chip.clock().hz()
}

/// Section 10.5.2: what PDIV divides by, while PEN is set. After a reset it is
/// 6.
#[test]
fn the_prescaler_divides_the_main_clock() {
    let mut mcu = chip();
    assert_eq!(mcu.get(MCLKCTRLB), 0x11);
    let divisions =
        [(0, 2), (1, 4), (2, 8), (3, 16), (4, 32), (5, 64), (8, 6), (9, 10), (10, 12), (11, 24)];
    for (pdiv, division) in divisions.into_iter().chain([(12, 48)]) {
        mcu.put(MCLKCTRLB, pdiv << 1 | 1).unwrap();
        mcu.run_for(5);
        assert!(hz(&mcu).abs_diff(20_000_000 / division) <= 1, "PDIV {pdiv}: {}", hz(&mcu));
    }
    mcu.put(MCLKCTRLB, 0).unwrap();
    mcu.run_for(5);
    assert_eq!(hz(&mcu), 20_000_000);
    assert_fault(&mcu.put(MCLKCTRLB, 6 << 1 | 1).unwrap_err(), "CLKCTRL", "PDIV");
}

/// Sections 10.3.4.1.2 and 10.5.4: the switch waits for OSCULP32K, which takes
/// 250 us (table 36-14) and four of its cycles, 122 us, with SOSC set.
#[test]
fn the_main_clock_switches_once_the_other_oscillator_has_started() {
    let mut mcu = chip();
    assert_eq!(mcu.get(MCLKSTATUS), 0x10);
    let start = mcu.now();
    mcu.put(MCLKCTRLB, 0).unwrap();
    mcu.put(MCLKCTRLA, 1).unwrap();
    assert!(mcu.advance_to(start + Time::from_us(370)).is_ok());
    assert_eq!((mcu.get(MCLKSTATUS), hz(&mcu)), (0x11, 20_000_000));
    assert!(mcu.advance_to(start + Time::from_us(500)).is_ok());
    assert_eq!((mcu.get(MCLKSTATUS), hz(&mcu)), (0x20, 32_768));
}

/// The chip starts from OSC20M divided by 6 again (table 10-1).
#[test]
fn a_reset_takes_the_main_clock_back() {
    let mut mcu = chip();
    mcu.put(MCLKCTRLB, 0).unwrap();
    mcu.run_for(10);
    mcu.reset(microsim_core::peripheral::Reset::External).unwrap();
    mcu.run_for(10);
    assert!(hz(&mcu).abs_diff(3_333_333) <= 1);
    assert_eq!(mcu.get(MCLKCTRLB), 0x11);
}

/// Section 10.5.3: LOCKEN locks MCLKCTRLA, MCLKCTRLB and itself until a reset.
#[test]
fn the_lock_keeps_the_main_clocks_registers() {
    let mut mcu = chip();
    mcu.put(MCLKLOCK, 1).unwrap();
    for (register, value) in [(MCLKLOCK, 0), (MCLKCTRLA, 1), (MCLKCTRLB, 0)] {
        mcu.put(register, value).unwrap();
    }
    let read = [MCLKLOCK, MCLKCTRLA, MCLKCTRLB].map(|register| mcu.get(register));
    assert_eq!(read, [1, 0, 0x11]);
}

/// Sections 10.5.5 and 10.5.4: RUNSTDBY keeps an oscillator on, and the status
/// bit stays clear if nothing uses it.
#[test]
fn an_oscillator_told_to_run_takes_four_cycles_to_switch_to() {
    let mut mcu = chip();
    mcu.put(OSC32KCTRLA, 2).unwrap();
    assert_eq!((mcu.get(OSC32KCTRLA), mcu.get(OSC20MCTRLA)), (2, 0));
    let start = mcu.now();
    assert!(mcu.advance_to(start + Time::from_ms(1)).is_ok());
    assert_eq!(mcu.get(MCLKSTATUS), 0x10);
    let start = mcu.now();
    mcu.put(MCLKCTRLA, 1).unwrap();
    assert!(mcu.advance_to(start + Time::from_us(120)).is_ok());
    assert_eq!(mcu.get(MCLKSTATUS), 0x11);
    assert!(mcu.advance_to(start + Time::from_us(500)).is_ok());
    assert_eq!(mcu.get(MCLKSTATUS), 0x20);
}

#[test]
fn a_clock_without_a_model_faults() {
    for (register, value, text) in [
        (MCLKCTRLA, 0x80, "CLKOUT"),
        (MCLKCTRLA, 0x02, "XOSC32K"),
        (MCLKCTRLA, 0x03, "EXTCLK"),
        (XOSC32KCTRLA, 0x01, "crystal"),
        (OSC20MCALIBA, 0x20, "calibration"),
    ] {
        assert_fault(&chip().put(register, value).unwrap_err(), "CLKCTRL", text);
    }
}

/// No document says what a second write of CLKSEL does before the first is
/// done.
#[test]
fn a_change_of_mind_during_a_switch_faults() {
    let mut mcu = chip();
    mcu.put(MCLKCTRLA, 1).unwrap();
    mcu.put(MCLKCTRLA, 1).unwrap();
    assert_fault(&mcu.put(MCLKCTRLA, 0).unwrap_err(), "CLKCTRL", "SOSC");
}
