//! The HSE from a clock on OSCIN, with OPT4's EXTCLK set: PA1 on the
//! STM8S103F3.

use microsim_core::FindingKind;
use microsim_core::sim::net::{DriverId, Electrical, Rails};

use super::*;

/// OPT4, with EXTCLK its bit 3. DS6120 rev 15 tables 11 and 12.
const OPT4: u32 = 0x4807;
const EXTCLK: u8 = 0x08;

const MHZ: u64 = 1_000_000;

fn clock(hz: u64, from: Time) -> Drive {
    Drive::Clock(Square::new(Frequency::from_hz(hz), from))
}

/// A chip of `device` with EXTCLK set, running `hex`, and a driver on PA1 with
/// a supply of `volts`.
fn driven_at(device: &'static Description, volts: f64, hex: &str) -> (Standalone, DriverId) {
    let mut mcu = bare_chip(device, hex);
    option_program(&mut mcu, OPT4, EXTCLK);
    mcu.volts_set(5.0);
    let vcc = mcu.sim.net_add("VX");
    let rails = Rails { vcc, gnd: mcu.rails.gnd };
    mcu.sim.source_add(vcc, rails.gnd, volts);
    let pa1 = mcu.pad("PA1").unwrap();
    let mut u2 = mcu.sim.component_build("U2", None).on(rails);
    let driver = u2.driver_add(pa1, Electrical::PLACEHOLDER);
    (mcu, driver)
}

/// An STM8S103F3 with a clock of `hz` from 0 s on.
fn on_clock(hz: u64, hex: &str) -> (Standalone, DriverId) {
    let (mut mcu, driver) = driven_at(stm8s103::device(), 5.0, hex);
    mcu.sim.drive(driver, clock(hz, Time::ZERO));
    (mcu, driver)
}

/// The CLK's fault of something undefined.
fn undefined(what: &'static str) -> ComponentFault {
    named("CLK", PeripheralFault::Undefined { what })
}

/// RM0016 rev 14 section 9.1.1: "The external clock signal [...] has to drive
/// the OSCIN pin", and "You select this mode by programming the EXTCLK option
/// bit".
///
/// The clock's edges are the chip's: 80 ns apart at 12.5 MHz.
#[test]
fn the_chip_runs_at_the_edges_of_the_clock_on_oscin() {
    let (mut mcu, _) = on_clock(12_500_000, AUTOMATIC);
    run(&mut mcu, Time::from_ms(1));
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xB4);
    assert_eq!(read(&mut mcu, ECKR_ADDR), 0x03);
    assert_eq!(sixteen_cycles(&mcu), Time::from_ns(16 * 80));
    let cycle = mcu.cycles();
    for edge in cycle..cycle + 10 {
        assert_eq!(mcu.time_of_cycle(edge).as_ps() % 80_000, 0);
    }
    let switched = marked(&mcu, "PD4").unwrap();
    assert!(switched < Time::from_us(100), "no crystal starts: {switched}");
}

/// A clock with the frequency that the chip has already, 2 MHz, still brings
/// its own edges, here 100 ns after the HSI's.
#[test]
fn a_clock_of_the_hsis_frequency_brings_its_edges() {
    let (mut mcu, driver) = driven_at(stm8s103::device(), 5.0, AUTOMATIC);
    mcu.sim.advance_to(Time::from_ns(100)).unwrap();
    mcu.sim.drive(driver, clock(2 * MHZ, Time::from_ns(100)));
    run(&mut mcu, Time::from_ms(1));
    assert_eq!(read(&mut mcu, CMSR_ADDR), 0xB4);
    assert_eq!(mcu.time_of_cycle(mcu.cycles()).as_ps() % 500_000, 100_000);
}

/// RM0016 rev 14 section 9.1.1: "In this mode, an external clock source must be
/// provided." A crystal is none.
#[test]
fn the_hse_without_a_clock_on_oscin_faults() {
    let what = "the HSE without a clock on OSCIN, which OPT4.EXTCLK selects";
    let (mut mcu, driver) = driven_at(stm8s103::device(), 5.0, START);
    mcu.sim.drive(driver, Drive::High);
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("CLK", what));

    let mut mcu = chip(START);
    option_program(&mut mcu, OPT4, EXTCLK);
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("CLK", what));
}

/// Without EXTCLK, OSCIN is the crystal's, as shipped, and a clock is none.
#[test]
fn a_clock_on_oscin_without_extclk_faults() {
    let (mut mcu, _) = on_clock(8 * MHZ, START);
    option_program(&mut mcu, OPT4, 0);
    let what = "the HSE on a board without a crystal (CLK_ECKR.HSEEN)";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("CLK", what));
}

/// DS6120 rev 15 table 32: fHSE_ext is 0 to 16 MHz on the STM8S103. DS5839 rev
/// 13 table 31: 0 to 24 MHz on the STM8S207.
#[test]
fn a_clock_above_fhse_ext_is_undefined() {
    let what = "a clock on OSCIN above the fHSE_ext of the chip's datasheet";
    for (device, most) in [(stm8s103::device(), 16 * MHZ), (stm8s207::device(), 24 * MHZ)] {
        let at = |hz| {
            let (mut mcu, driver) = driven_at(device, 5.0, START);
            mcu.sim.drive(driver, clock(hz, Time::ZERO));
            mcu
        };
        for hz in [100_000, most] {
            run(&mut at(hz), Time::from_us(100));
        }
        assert_eq!(fault_by(&mut at(most + 1), Time::from_ms(1)), undefined(what));
    }
}

/// RM0016 rev 14 section 9.1.1: "For clock frequencies above 16 MHz, Flash
/// /data EEPROM access must be configured for 1 wait state", which the FLASH
/// refuses.
#[test]
fn switching_to_a_clock_above_16_mhz_faults() {
    let (mut mcu, driver) = driven_at(stm8s207::device(), 5.0, AUTOMATIC);
    mcu.sim.drive(driver, clock(24 * MHZ, Time::ZERO));
    let what = "a master clock above 16 MHz, which needs the flash wait state of OPT7";
    assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("CLK", what));
}

/// DS6120 rev 15 table 32: VHSEH is 0.7 VDD at least, 3.5 V at 5 V.
#[test]
fn a_clock_that_does_not_reach_vhseh_is_a_finding() {
    let findings = |volts| {
        let (mut mcu, driver) = driven_at(stm8s103::device(), volts, START);
        mcu.sim.drive(driver, clock(8 * MHZ, Time::ZERO));
        mcu.sim.allow(FindingKind::UnknownInput);
        run(&mut mcu, Time::from_us(100));
        mcu.sim.findings().iter().map(|finding| (finding.kind, finding.by)).collect::<Vec<_>>()
    };
    assert_eq!(findings(3.6), []);
    assert_eq!(findings(3.3), [(FindingKind::UnknownInput, "the HSE")]);
}

/// RM0016 rev 14 section 9.1.1: the clock drives OSCIN "while the OSCOUT pin is
/// available as standard I/O".
#[test]
fn oscout_stays_the_ports_with_a_clock_on_oscin() {
    // An output on PA2 and then the HSE, and a pull-up there.
    for hex in [
        stm8_asm!("mov 0x5002, #0x04\n mov 0x50C1, #0x01\n jra ."),
        stm8_asm!("mov 0x5003, #0x04\n mov 0x50C1, #0x01\n jra ."),
    ] {
        let (mut mcu, _) = on_clock(8 * MHZ, hex);
        run(&mut mcu, Time::from_us(100));
        assert_eq!(read(&mut mcu, ECKR_ADDR), 0x03);
    }
    // The HSE, and then an output or a pull-up on PA1.
    let what = "an output or a pull-up on OSCIN while the HSE runs from its clock";
    for hex in [
        stm8_asm!("mov 0x50C1, #0x01\n mov 0x5002, #0x02\n jra ."),
        stm8_asm!("mov 0x50C1, #0x01\n mov 0x5003, #0x02\n jra ."),
    ] {
        let (mut mcu, _) = on_clock(8 * MHZ, hex);
        assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("PA", what));
    }
}

/// The manual describes what a crystal's failure does with the clock security
/// system, "in quartz crystal configuration" (RM0016 rev 14 section 9.6), and
/// not what the chip does without its clock.
#[test]
fn a_clock_that_changes_while_the_hse_runs_faults() {
    let what = "a change of the clock on OSCIN while the HSE runs from it";
    let later = Time::from_us(500);
    for hex in [START, AUTOMATIC] {
        for drive in [Drive::Low, clock(9 * MHZ, Time::ZERO), clock(8 * MHZ, Time::from_ns(3))] {
            let (mut mcu, driver) = on_clock(8 * MHZ, hex);
            mcu.driver_schedule(driver, drive, later);
            assert_eq!(fault_by(&mut mcu, Time::from_ms(1)), unmodelled_in("CLK", what));
        }
    }
}

/// RM0016 rev 14 section 10.2.2: "the master clock is stopped" in Halt mode,
/// and the HSE with it, so its clock may stop. With FHWU the chip wakes on the
/// HSI (section 9.1.2), and the HSE needs its clock again as HSEEN stays set.
#[test]
fn the_clock_may_stop_in_halt_mode() {
    for back in [true, false] {
        let (mut mcu, driver) = on_clock(8 * MHZ, HALTING_ON_THE_HSE);
        fall_at_edge(&mut mcu);
        mcu.driver_schedule(driver, Drive::Low, EDGE - Time::from_us(500));
        if back {
            let from = EDGE - Time::from_us(100);
            mcu.driver_schedule(driver, clock(4 * MHZ, from), from);
            run(&mut mcu, EDGE + Time::from_us(100));
            assert_eq!(read(&mut mcu, CMSR_ADDR), 0xE1);
            assert_eq!(read(&mut mcu, ECKR_ADDR), 0x03);
        } else {
            let what = "the HSE without a clock on OSCIN, which OPT4.EXTCLK selects";
            let fault = fault_by(&mut mcu, EDGE + Time::from_us(100));
            assert_eq!(fault, unmodelled_in("CLK", what));
        }
    }
}
