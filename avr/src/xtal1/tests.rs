//! A chip on a clock from outside. DS40002061B section 9.8, unless a test says
//! otherwise.

use microsim_core::sim::net::{Drive, DriverId, Electrical, Rails};
use microsim_core::units::Frequency;
use microsim_core::{Fault, FindingKind};

use super::*;
use crate::asm::Asm;
use crate::chip::{Standalone, Stop};
use crate::clock_switch::{CLKSEL0, CLKSEL1, CLKSTA};
use crate::testing::{Board, build_for, in_atmega328p, in_peripheral, in_u1};
use crate::{atmega32u4, atmega328p};

const MHZ: u64 = 1_000_000;

fn ns(ns: u64) -> Time {
    Time::from_ns(ns)
}

/// An ATmega328P that is to run from a clock on XTAL1, undivided and without
/// the start-up time, and goes round a loop.
fn board() -> Board {
    let board = Board::new(atmega328p::device()).fuse("CKSEL", 0b0000).unprogram("CKDIV8");
    board.skip_start_up()
}

/// `board` running `program`, with a driver on XTAL1, called `pin`, by X1 on
/// `volts`.
fn driven(
    board: Board,
    pin: &str,
    volts: f64,
    program: impl FnOnce(&mut Asm),
) -> (Standalone, DriverId) {
    let mut mcu = build_for(board, program);
    let net = mcu.pad(pin).unwrap();
    let vcc = mcu.sim.net_add("VX");
    let rails = Rails { vcc, gnd: mcu.rails.gnd };
    mcu.sim.source_add(vcc, rails.gnd, volts);
    let driver =
        mcu.sim.component_build("X1", None).on(rails).driver_add(net, Electrical::PLACEHOLDER);
    (mcu, driver)
}

/// A chip that goes round a loop, with a driver on XTAL1.
fn looping(board: Board) -> (Standalone, DriverId) {
    driven(board, "PB6", 5.0, |p| {
        let top = p.here();
        p.nop().rjmp(top);
    })
}

fn clock(hz: u64, from: Time) -> Drive {
    Drive::Clock(Square::new(Frequency::from_hz(hz), from))
}

/// The fault of what watches XTAL1.
fn faulted(fault: PeripheralFault) -> Result<Stop, Fault> {
    Err(in_atmega328p(in_peripheral("XTAL1", fault)))
}

fn undefined(what: &'static str) -> Result<Stop, Fault> {
    faulted(PeripheralFault::Undefined { what })
}

fn unmodelled(what: &'static str) -> Result<Stop, Fault> {
    faulted(PeripheralFault::Unmodelled { what })
}

/// The chip's edges are the rising edges of the clock, also of one that runs
/// before the chip starts to.
#[test]
fn the_chip_runs_at_the_edges_of_the_clock() {
    let (mut mcu, driver) = looping(board());
    mcu.sim.allow(FindingKind::NoClock);
    mcu.driver_schedule(driver, clock(8 * MHZ, ns(970)), ns(1_000));
    mcu.advance_to(ns(10_000)).unwrap();
    // The first rising edge after the clock is on the net.
    assert_eq!(mcu.time_of_cycle(0), ns(1_095));
    assert_eq!(mcu.time_of_cycle(8), ns(2_095));
    assert_eq!(mcu.chip.clock().hz(), 8 * MHZ);
}

/// Table 9-15 has no lowest frequency.
#[test]
fn the_chip_runs_from_a_slow_clock() {
    let (mut mcu, driver) = looping(board());
    mcu.drive(driver, clock(100, Time::ZERO));
    assert_eq!(mcu.run(10), Ok(Stop::Deadline));
    assert_eq!(mcu.now(), Time::from_ms(100));
}

/// A clock whose frequency is that of another over a divider.
#[test]
fn a_divided_clock_has_to_be_a_whole_number_of_hertz() {
    let start = |hz, divider| {
        let (mut mcu, driver) = looping(board());
        let square = Square::new(Frequency::from_hz(hz), Time::ZERO).divided_by(divider);
        mcu.drive(driver, Drive::Clock(square));
        mcu.start().map(|()| mcu.chip.clock().hz())
    };
    assert_eq!(start(16 * MHZ, 4), Ok(4 * MHZ));
    let what = "a clock on XTAL1 that is not a whole number of hertz";
    let fault = in_peripheral("SYSTEM", PeripheralFault::Unmodelled { what });
    assert_eq!(start(16 * MHZ, 3), Err(in_atmega328p(fault)));
}

/// A chip whose clock is not there with its power reports that, and does
/// nothing.
#[test]
fn a_missing_clock_is_a_finding() {
    let (mut mcu, _) = looping(board());
    let fault = mcu.run_until(Time::from_ms(1)).unwrap_err();
    assert_eq!(
        fault.to_string(),
        "U1 (ATmega328P-AU): XTAL1 had no clock on PB6 at 1 ps (allow NoClock findings if intended)"
    );
    assert!(!mcu.chip.started());
}

/// Where that is allowed, it waits, and starts with the clock. Table 9-16: the
/// start-up time is 14 CK, so it counts from there.
#[test]
fn a_chip_waits_for_its_clock() {
    let board = Board::new(atmega328p::device()).fuse("CKSEL", 0b0000).unprogram("CKDIV8");
    let (mut mcu, driver) = driven(board.fuse("SUT", 0b00), "PB6", 5.0, |p| {
        p.sbi(0x04, 5).sbi(0x05, 5).halt();
    });
    mcu.sim.allow(FindingKind::NoClock);
    let led = mcu.pad("PB5").unwrap();
    assert_eq!(mcu.advance_to(Time::from_ms(1)), Ok(Stop::Deadline));
    assert!(!mcu.chip.started());
    assert_eq!(mcu.sim.findings().len(), 1, "reported once");

    mcu.drive(driver, clock(MHZ, Time::from_ms(1)));
    mcu.advance_to(Time::from_ms(2)).unwrap();
    assert_eq!(mcu.time_of_cycle(0), Time::from_ms(1));
    // 14 CK, and two cycles for each SBI.
    let rise = mcu.nets().changes_in(led, ..).next_back().unwrap();
    assert_eq!(rise.time, Time::from_ms(1) + Time::from_us(18));
}

/// "A variation in frequency of more than 2% from one clock cycle to the next
/// can lead to unpredictable behavior."
#[test]
fn a_change_of_more_than_2_percent_is_a_fault() {
    let change = |drive: Drive| {
        let (mut mcu, driver) = looping(board());
        mcu.drive(driver, clock(10 * MHZ, Time::ZERO));
        mcu.driver_schedule(driver, drive, ns(1_000));
        mcu.run_until(ns(2_000))
    };
    let by_more = undefined("changing the clock on XTAL1 by more than 2 % outside a reset");
    assert_eq!(change(clock(8 * MHZ, ns(1_000))), by_more);
    // A period of 102.1 ns.
    assert_eq!(change(clock(9_794_319, ns(1_000))), by_more);
    let stopped = undefined("stopping the clock on XTAL1 outside a reset");
    assert_eq!(change(Drive::Low), stopped);
    assert_eq!(change(Drive::HighZ), stopped);
    // Within 2 %, and the same frequency from another edge.
    let another = unmodelled("another clock on XTAL1 while the chip runs from it");
    assert_eq!(change(clock(9_900_000, ns(1_000))), another);
    assert_eq!(change(clock(10 * MHZ, ns(980))), another);
    // The same clock.
    assert_eq!(change(clock(10 * MHZ, Time::ZERO)), Ok(Stop::Deadline));
}

/// "If changes of more than 2% is required, ensure that the MCU is kept in
/// Reset during the changes." That is allowed, but not modelled.
#[test]
fn a_change_during_a_reset_is_not_modelled() {
    let (mut mcu, driver) = looping(board());
    mcu.drive(driver, clock(10 * MHZ, Time::ZERO));
    let (reset, rails) = (mcu.pad("PC6").unwrap(), mcu.rails);
    let mut s1 = mcu.sim.component_build("S1", None).on(rails);
    let button = s1.driver_add(reset, Electrical::PLACEHOLDER);
    mcu.driver_schedule(button, Drive::Low, ns(1_000));
    mcu.driver_schedule(driver, clock(8 * MHZ, ns(5_000)), ns(5_000));
    let during = unmodelled("a change of the clock on XTAL1 during a reset");
    assert_eq!(mcu.run_until(ns(10_000)), during);
}

/// A clock of 3.3 V does not reach VIH1 at 5 V, so the chip may not see it.
///
/// Table 30-1: from a VCC of 2.4 V, VIH1 is 0.7 VCC, which is 3.5 V.
#[test]
fn a_clock_that_does_not_reach_vih1_is_a_finding() {
    let run = |volts, allow: bool| {
        let (mut mcu, driver) = driven(board(), "PB6", volts, |p| {
            p.nop().halt();
        });
        mcu.volts_set(5.0);
        if allow {
            mcu.sim.allow(FindingKind::UnknownInput);
        }
        mcu.drive(driver, clock(8 * MHZ, Time::ZERO));
        let result = mcu.run(100).map_err(|fault| fault.to_string());
        let findings: Vec<_> = mcu.sim.findings().iter().map(|f| (f.kind, f.by)).collect();
        (result, findings)
    };
    assert_eq!(run(3.6, false), (Ok(Stop::Halted), vec![]));
    let (result, _) = run(3.3, false);
    let message = "U1 (ATmega328P-AU): XTAL1 read an input whose level nobody knows on PB6 at 0 s \
                   (allow UnknownInput findings if intended)";
    assert_eq!(result, Err(message.into()));
    let expected = vec![(FindingKind::UnknownInput, "XTAL1")];
    assert_eq!(run(3.3, true), (Ok(Stop::Halted), expected), "it may work");
}

/// A supply that rises while the chip runs takes VIH1 past the clock.
#[test]
fn a_clock_that_no_longer_reaches_vih1_is_a_finding() {
    let (mut mcu, driver) = driven(board(), "PB6", 3.3, |p| {
        let top = p.here();
        p.nop().rjmp(top);
    });
    mcu.volts_set(3.3);
    mcu.drive(driver, clock(8 * MHZ, Time::ZERO));
    assert_eq!(mcu.run_until(ns(1_000)), Ok(Stop::Deadline));
    mcu.volts_set(5.0);
    let fault = mcu.run_until(ns(2_000)).unwrap_err().to_string();
    assert!(fault.contains("XTAL1 read an input whose level nobody knows on PB6"), "{fault}");
}

/// Two clocks on XTAL1 leave none.
#[test]
fn two_clocks_on_xtal1_are_no_clock() {
    let (mut mcu, driver) = looping(board());
    let (net, rails) = (mcu.pad("PB6").unwrap(), mcu.rails);
    let mut x2 = mcu.sim.component_build("X2", None).on(rails);
    let other = x2.driver_add(net, Electrical::PLACEHOLDER);
    mcu.drive(driver, clock(8 * MHZ, Time::ZERO));
    mcu.drive(other, clock(10 * MHZ, Time::ZERO));
    mcu.run_until(ns(1_000)).unwrap_err();
    assert!(!mcu.chip.started());
}

/// An ATmega32U4 on its RC oscillator, undivided, with a driver on XTAL1.
fn atmega32u4(program: impl FnOnce(&mut Asm)) -> (Standalone, DriverId) {
    let board = Board::new(atmega32u4::device()).fuse("CKSEL", 0b0010).unprogram("CKDIV8");
    let board = board.unprogram("JTAGEN").unprogram("HWBE").skip_start_up();
    driven(board, "XTAL1", 5.0, program)
}

/// Start the external clock with the clock switch, and wait for it: Atmel-7766J
/// section 6.10.2.
fn start_external(p: &mut Asm) {
    p.ldi(16, 0b0010_0000).sts(CLKSEL1, 16);
    p.ldi(16, RCE | EXTE).sts(CLKSEL0, 16);
    let wait = p.here();
    p.lds(17, CLKSTA).cpi(17, 0b11).brne(wait);
}

const RCE: u8 = 1 << 3;
const EXTE: u8 = 1 << 2;
const CLKS: u8 = 1 << 0;

/// Firmware that switches to the clock on XTAL1 has the CPU at its edges, and
/// from then on it has to stay. Atmel-7766J section 6.10.2 and 6.6.
#[test]
fn the_clock_switch_runs_the_cpu_at_the_edges_of_the_clock() {
    let (mut mcu, driver) = atmega32u4(|p| {
        start_external(p);
        p.ldi(16, RCE | EXTE | CLKS).sts(CLKSEL0, 16);
        let top = p.here();
        p.nop().rjmp(top);
    });
    // 125 ns, 30 ns after the RC oscillator's.
    mcu.sim.advance_to(ns(30)).unwrap();
    mcu.drive(driver, clock(8 * MHZ, ns(30)));
    mcu.run_until(ns(20_000)).unwrap();
    let edge = mcu.time_of_cycle(mcu.cycles());
    assert_eq!((edge - ns(30)).as_ps() % 125_000, 0, "{edge}");
    mcu.drive(driver, Drive::Low);
    let what = "stopping the clock on XTAL1 outside a reset";
    let fault = in_peripheral("XTAL1", PeripheralFault::Undefined { what });
    assert_eq!(mcu.run_until(ns(30_000)), Err(in_u1("ATmega32U4-AU", fault)));
}

/// While the clock switch does not have the external clock enabled, the clock
/// may do as it likes.
#[test]
fn a_clock_that_the_chip_does_not_use_may_change() {
    let (mut mcu, driver) = atmega32u4(|p| {
        start_external(p);
        p.ldi(16, RCE).sts(CLKSEL0, 16);
        let top = p.here();
        p.nop().rjmp(top);
    });
    mcu.drive(driver, clock(8 * MHZ, Time::ZERO));
    mcu.run_until(ns(20_000)).unwrap();
    mcu.drive(driver, clock(MHZ, ns(20_000)));
    assert_eq!(mcu.run_until(ns(30_000)), Ok(Stop::Deadline));
}

/// PCINT6 is on XTAL1, and would sample the chip's clock with itself, which no
/// datasheet describes. PCMSK0 is at 0x6B, and PCICR at 0x68.
#[test]
fn a_pin_change_interrupt_on_the_clock_is_a_fault() {
    let (mut mcu, driver) = driven(board(), "PB6", 5.0, |p| {
        p.ldi(16, 1 << 6).sts(0x6B, 16).ldi(16, 1).sts(0x68, 16).halt();
    });
    mcu.drive(driver, clock(8 * MHZ, Time::ZERO));
    let what = "a pin change interrupt on the clock that the chip runs from (PCMSK)";
    let fault = in_peripheral("EXINT", PeripheralFault::Undefined { what });
    assert_eq!(mcu.run(100), Err(in_atmega328p(fault)));
}

/// The clock's edges wake nothing: a chip that has nothing to do leaves nothing
/// pending.
#[test]
fn an_idle_chip_does_not_wake_at_the_clocks_edges() {
    let (mut mcu, driver) = driven(board(), "PB6", 5.0, |p| {
        p.nop().halt();
    });
    mcu.drive(driver, clock(8 * MHZ, Time::ZERO));
    assert_eq!(mcu.run(100), Ok(Stop::Halted));
}
