//! The LPCOMP. 4413_417 v1.11 section 6.12.

use microsim_core::sim::Time;
use microsim_core::sim::net::SourceId;
use microsim_core::units::Voltage;
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, idle, wait};
use crate::comp::{COMP, NONE, WENT_DOWN, WENT_UP, crossings, hold, move_to};

const START: u32 = COMP;
const STOP: u32 = COMP + 0x004;
const SAMPLE: u32 = COMP + 0x008;
const READY: u32 = COMP + 0x100;
const SHORTS: u32 = COMP + 0x200;
const INTENSET: u32 = COMP + 0x304;
const RESULT: u32 = COMP + 0x400;
const ENABLE: u32 = COMP + 0x500;
const PSEL: u32 = COMP + 0x504;
const REFSEL: u32 = COMP + 0x508;
const EXTREFSEL: u32 = COMP + 0x50C;
const ANADETECT: u32 = COMP + 0x520;
const HYST: u32 = COMP + 0x538;

const RESETREAS: u32 = 0x4000_0400;
const SYSTEMOFF: u32 = 0x4000_0500;

/// REFSEL.
const AREF: u32 = 7;

/// A chip on 3.2 V whose LPCOMP has `registers`, compares AIN2 at `millivolts`
/// and is ready.
fn ready(registers: &[(u32, u32)], millivolts: i64) -> (Standalone, SourceId) {
    let mut mcu = idle();
    mcu.volts_set(Voltage::from_mv(3200));
    hold(&mut mcu, "P0.03", 1000);
    let input = hold(&mut mcu, "P0.04", millivolts);
    for &(register, value) in registers.iter().chain(&[(PSEL, 2), (ENABLE, 1), (START, 1)]) {
        mcu.set(register, value);
    }
    wait(&mut mcu, Time::from_us(141));
    assert_eq!(mcu.get(READY), 1);
    (mcu, input)
}

/// Section 6.12.4.1: tSTARTUP is 140 µs.
#[test]
fn the_comparator_is_ready_after_its_start_up_time() {
    let mut mcu = idle();
    hold(&mut mcu, "P0.02", 0);
    mcu.set(INTENSET, 1);
    mcu.set(ENABLE, 1);
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_ns(139_900));
    assert_eq!(mcu.get(READY), 0);
    wait(&mut mcu, Time::from_ns(200));
    assert_eq!(mcu.get(READY), 1);
    assert!(mcu.requested(19));
}

/// Section 6.12.3.14: the parts of VDD, in sixteenths, which are 200 mV each
/// here, and AREF, which is 1 V on AIN1.
#[test]
fn the_reference_is_a_part_of_vdd_or_a_pin() {
    let sixteenths = [2, 4, 6, 8, 10, 12, 14, 5, 1, 3, 5, 7, 9, 11, 13, 15];
    for (refsel, sixteenths) in (0..).zip(sixteenths) {
        let threshold = 200 * sixteenths;
        let registers = [(REFSEL, refsel), (EXTREFSEL, 1), (SHORTS, 1)];
        let (mut mcu, input) = ready(&registers, threshold - 2);
        assert_eq!(mcu.get(RESULT), 0);
        move_to(&mut mcu, input, threshold + 2);
        wait(&mut mcu, Time::from_us(6));
        assert_eq!(crossings(&mut mcu), WENT_UP, "{refsel}");
        mcu.set(SAMPLE, 1);
        assert_eq!(mcu.get(RESULT), 1);
    }
}

/// Section 6.12: "the upward crossing level becomes (VIN- + VHYST/2), and the
/// downward crossing level becomes (VIN- - VHYST/2)". VHYST is 35 mV.
#[test]
fn the_hysteresis_is_half_to_each_side() {
    let (mut mcu, input) = ready(&[(REFSEL, 3), (HYST, 1)], 0);
    let steps = [(1615, NONE), (1620, WENT_UP), (1585, NONE), (1580, WENT_DOWN)];
    for (millivolts, events) in steps {
        move_to(&mut mcu, input, millivolts);
        wait(&mut mcu, Time::from_us(6));
        assert_eq!(crossings(&mut mcu), events, "{millivolts}");
    }
}

/// The document has no time for the events. They came 1.9 µs after the input
/// moved on an nRF52840-QIAA-D.
#[test]
fn an_event_comes_after_less_than_the_time_to_anadetect() {
    let (mut mcu, input) = ready(&[], 0);
    move_to(&mut mcu, input, 3000);
    wait(&mut mcu, Time::from_ns(1_780));
    assert_eq!(crossings(&mut mcu), NONE);
    wait(&mut mcu, Time::from_ns(40));
    assert_eq!(crossings(&mut mcu), WENT_UP);
}

/// nrfx's driver disables the LPCOMP and has a STOP after that.
#[test]
fn disabling_the_comparator_stops_it() {
    let (mut mcu, input) = ready(&[], 0);
    mcu.set(ENABLE, 0);
    mcu.set(STOP, 1);
    move_to(&mut mcu, input, 3000);
    wait(&mut mcu, Time::from_us(10));
    assert_eq!(crossings(&mut mcu), NONE);
}

/// Section 6.12: "The LPCOMP can wake up the system from System OFF by
/// asserting the ANADETECT signal", "no events will be generated", and "all
/// LPCOMP registers will be reset". Section 5.3.7.11: LPCOMP is bit 17 of
/// RESETREAS. The chip starts tLPCANADET, 5 µs, and tOFF2ON, 16.5 µs, after the
/// crossing.
#[test]
fn a_crossing_wakes_the_chip_from_system_off() {
    // ANADETECT: a crossing either way, up or down.
    for (anadetect, first, second) in [(0, 0, 3000), (0, 3000, 0), (1, 0, 3000), (2, 3000, 0)] {
        let (mut mcu, input) = ready(&[(ANADETECT, anadetect)], first);
        mcu.set(SYSTEMOFF, 1);
        wait(&mut mcu, Time::from_ms(10));
        assert!(mcu.chip.held_in_reset());
        let crossed = mcu.now();
        move_to(&mut mcu, input, second);
        wait(&mut mcu, Time::from_us(30));
        let started = mcu.time_of_cycle(mcu.chip.running_since().unwrap());
        let took = started - crossed;
        assert!(took >= Time::from_ns(21_500) && took < Time::from_ns(21_600), "{took}");
        assert_eq!(mcu.get(RESETREAS), 1 << 17);
        assert_eq!([ENABLE, PSEL, ANADETECT, READY].map(|register| mcu.get(register)), [0; 4]);
        assert_eq!(crossings(&mut mcu), NONE);
    }
}

/// Section 6.12.3.16: "Generate ANADETECT on upward crossing only", and on a
/// downward one.
#[test]
fn a_crossing_the_other_way_does_not_wake_the_chip() {
    for (anadetect, first, second) in [(1, 3000, 0), (2, 0, 3000)] {
        let (mut mcu, input) = ready(&[(ANADETECT, anadetect)], first);
        mcu.set(SYSTEMOFF, 1);
        wait(&mut mcu, Time::from_us(10));
        move_to(&mut mcu, input, second);
        wait(&mut mcu, Time::from_ms(1));
        assert!(mcu.chip.held_in_reset());
        // It goes on comparing.
        move_to(&mut mcu, input, first);
        wait(&mut mcu, Time::from_ms(1));
        assert!(!mcu.chip.held_in_reset());
    }
}

/// Section 6.12: "it is not allowed to go to System OFF when a READY event is
/// pending to be generated."
#[test]
fn system_off_before_ready_is_a_fault() {
    let mut mcu = idle();
    hold(&mut mcu, "P0.02", 0);
    mcu.set(ENABLE, 1);
    mcu.set(START, 1);
    let end = mcu.now() + Time::from_us(10);
    assert!(mcu.try_set(SYSTEMOFF, 1).is_err() || mcu.advance_to(end).is_err());
}

/// What the document does not define or allow. A value that only the COMP has
/// is refused once the LPCOMP starts.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    let mut mcu = idle();
    for (register, value) in [(REFSEL, AREF), (EXTREFSEL, 2), (ENABLE, 1)] {
        mcu.set(register, value);
    }
    assert!(mcu.try_set(START, 1).is_err());
    assert!(idle().try_set(ANADETECT, 3).is_err());
    for (register, value) in [(START, 1), (REFSEL, 1), (HYST, 1), (ENABLE, 2)] {
        let (mut mcu, _) = ready(&[], 0);
        assert!(mcu.try_set(register, value).is_err(), "{register:#x}");
    }
}
