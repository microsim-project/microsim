//! Tests of the HSE's bypass, on whole chips.
//!
//! RM is the PY32F030 Reference Manual V1.6, and DS the PY32F030 Datasheet
//! V1.8.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Square};
use microsim_core::units::Frequency;

use super::*;
use crate::testing::Bench;
use crate::{py32f002a, py32f003, py32f040};

const BASE: u32 = 0x4002_1000;
const GPIOF_MODER: u32 = 0x5000_1400;
const MHZ: u64 = 1_000_000;

fn clock(hz: u64, from: Time) -> Drive {
    Drive::Clock(Square::new(Frequency::from_hz(hz), from))
}

/// `b` with port F clocked, HSE_FREQ at 01, and a clock of `hz` on PF0.
fn bench_of(mut b: Bench, hz: u64) -> (Bench, DriverId) {
    let ecscr = b.read(ECSCR);
    b.set(ECSCR, ecscr | 0b01 << 2);
    with_clock(b, hz)
}

/// `b` with port F clocked, and a clock of `hz` on PF0.
fn with_clock(mut b: Bench, hz: u64) -> (Bench, DriverId) {
    b.set(0x34, 1 << 5);
    let (rails, net) = (b.mcu.rails, b.mcu.pad("PF0").unwrap());
    let mut u2 = b.mcu.sim.build_component("U2", None).on(rails);
    let driver = u2.add_driver(net, Electrical::PLACEHOLDER);
    b.mcu.sim.drive(driver, clock(hz, Time::ZERO));
    (b, driver)
}

fn bench(hz: u64) -> (Bench, DriverId) {
    bench_of(Bench::new(BASE), hz)
}

/// RM section 8.1.1: with "the HSEBYP and HSEON bits of RCC_CR", the "external
/// clock source will be input into the chip through PF0".
///
/// The clock's edges are HCLK's. At 12.5 MHz they are 80 ns apart.
#[test]
fn the_chip_runs_at_the_edges_of_the_clock_on_pf0() {
    let (mut b, _) = bench(12_500_000);
    b.set(CR, HSION | HSEBYP | HSEON).set(CFGR, HSE);
    let until = b.mcu.now() + Time::from_us(10);
    b.mcu.advance_to(until).unwrap();
    assert_eq!(b.read(CR), HSION | HSIRDY | HSEBYP | HSEON | HSERDY);
    assert_eq!((b.read(CFGR), b.mcu.chip.clock().hz()), (HSE << 3 | HSE, 12_500_000));
    let cycle = b.mcu.chip.clock().edge_at_or_after(b.mcu.now());
    for edge in cycle..cycle + 10 {
        assert_eq!(b.mcu.time_of_cycle(edge).as_ps() % 80_000, 0);
    }
}

/// RM section 8.1.1: "PF1 is used as GPIO."
#[test]
fn pf1_stays_a_gpio_pin_while_the_hse_is_bypassed() {
    let (mut b, _) = bench(8 * MHZ);
    b.set(CR, HSION | HSEBYP | HSEON);
    let moder = b.mcu.read(GPIOF_MODER, Size::Word).unwrap() & !(0b11 << 2) | 0b01 << 2;
    b.mcu.write(GPIOF_MODER, Size::Word, moder).unwrap();
    let fault = b.mcu.write(GPIOF_MODER, Size::Word, moder & !0b11).unwrap_err().to_string();
    assert!(fault.contains("a change of a GPIO pin that the HSE has"), "{fault}");
}

/// RM section 9.3.13: with HSEON set, "the corresponding port needs to be
/// configured as an analog port by software".
#[test]
fn pf0_has_to_be_in_analog_mode() {
    let (mut b, _) = bench(8 * MHZ);
    let moder = b.mcu.read(GPIOF_MODER, Size::Word).unwrap();
    b.mcu.write(GPIOF_MODER, Size::Word, moder & !0b11).unwrap();
    let fault = b.refused(CR, HSION | HSEBYP | HSEON);
    assert!(fault.contains("the HSE bypass with its pin not in analog mode"), "{fault}");
}

/// DS table 5-11: fHSE_ext is 32 MHz at most. PY32F003 Datasheet V1.9 table
/// 5-11: 1 to 32 MHz. PY32F002A Datasheet V0.2 table 5-11: 24 MHz at most.
#[test]
fn a_clock_outside_the_datasheets_range_is_a_fault() {
    /// A chip, and the slowest and the fastest clock tested on it.
    type Limits = (fn() -> Bench, u64, u64);
    let f030 = || Bench::new(BASE);
    let f003 = || Bench::with(py32f003::Config::new(py32f003::device()), BASE);
    let f002a = || Bench::with(py32f002a::Config::new(py32f002a::device()), BASE);
    let chips: [Limits; 3] =
        [(f030, 100_000, 32 * MHZ), (f003, MHZ, 32 * MHZ), (f002a, 100_000, 24 * MHZ)];
    for (chip, least, most) in chips {
        for hz in [least, most] {
            bench_of(chip(), hz).0.set(CR, HSION | HSEBYP | HSEON);
        }
        let fault = bench_of(chip(), most + 1).0.refused(CR, HSION | HSEBYP | HSEON);
        assert!(fault.contains("outside the datasheet's range"), "{fault}");
    }
    let fault = bench_of(f003(), MHZ - 1).0.refused(CR, HSION | HSEBYP | HSEON);
    assert!(fault.contains("outside the datasheet's range"), "{fault}");
}

/// RM section 8.6.5: HSE_FREQ at 00 is for an HSE that is off.
#[test]
fn a_bypassed_hse_needs_hse_freq() {
    let (mut b, _) = bench(8 * MHZ);
    b.set(ECSCR, ECSCR_RESET);
    let fault = b.refused(CR, HSION | HSEBYP | HSEON);
    assert!(fault.contains("HSE_FREQ at 00"), "{fault}");
}

/// RM section 8.6.1: "The HSEBYP bit is set only when the HSE external crystal
/// is disabled."
#[test]
fn hsebyp_does_not_change_while_hseon_is_set() {
    let (mut b, _) = bench(8 * MHZ);
    b.set(CR, HSION | HSEBYP | HSEON);
    let fault = b.refused(CR, HSION | HSEON);
    assert!(fault.contains("a change of RCC_CR's HSEBYP while HSEON is set"), "{fault}");
}

/// The manual does not say what becomes of the chip when the clock stops, but
/// for the clock security system, which has no model.
#[test]
fn a_clock_that_stops_while_hseon_is_set_is_a_fault() {
    let (mut b, driver) = bench(8 * MHZ);
    b.set(CR, HSION | HSEBYP | HSEON);
    b.mcu.sim.drive(driver, Drive::Low);
    let until = b.mcu.now() + Time::from_us(1);
    let fault = b.mcu.advance_to(until).unwrap_err().to_string();
    assert!(fault.contains("a change of the clock on the HSE's pin"), "{fault}");
}

/// RM section 8.6.1 has one reset value for RCC_CR, with HSEBYP clear.
#[test]
fn a_reset_clears_hsebyp() {
    let (mut b, _) = bench(8 * MHZ);
    b.set(CR, HSION | HSEBYP | HSEON);
    b.system_reset();
    assert_eq!(b.read(CR), HSION | HSIRDY);
}

/// PY32F040 Reference Manual V0.2 section 8.5.5: HSE_STARTUP counts 2048, 1024
/// or 4096 clocks of the HSE before HSERDY, or 1 at 11.
#[test]
fn hserdy_follows_the_clocks_that_hse_startup_counts_on_the_py32f040() {
    for (startup, clocks) in [(0b00, 2048), (0b01, 1024), (0b10, 4096), (0b11, 1)] {
        let config = py32f003::Config::new(py32f040::device());
        let (mut b, _) = with_clock(Bench::with(config, BASE), 8 * MHZ);
        b.set(ECSCR, F040_ECSCR_RESET | startup << 3);
        b.set(CR, HSION | HSEBYP | HSEON);
        let start = b.mcu.now();
        while b.read(CR) & HSERDY == 0 {
            let next = b.mcu.now() + Time::from_ns(125);
            b.mcu.advance_to(next).unwrap();
        }
        let took = b.mcu.now() - start;
        // From the first of the edges to the last.
        let expected = Time::from_ns(125 * (clocks - 1));
        let latest = expected + Time::from_ns(500);
        assert!((expected..=latest).contains(&took), "{startup:#04b}: {took}");
        b.set(CFGR, HSE);
        assert_eq!(b.read(CFGR), HSE << 3 | HSE);
    }
}
