//! The COMP. 4413_417 v1.11 section 6.5.

use microsim_core::sim::Time;
use microsim_core::sim::net::SourceId;
use microsim_core::units::Voltage;
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, idle, wait};

pub const COMP: u32 = 0x4001_3000;
const START: u32 = COMP;
const STOP: u32 = COMP + 0x004;
const SAMPLE: u32 = COMP + 0x008;
const READY: u32 = COMP + 0x100;
const DOWN: u32 = COMP + 0x104;
const UP: u32 = COMP + 0x108;
const CROSS: u32 = COMP + 0x10C;
const SHORTS: u32 = COMP + 0x200;
const INTENSET: u32 = COMP + 0x304;
const RESULT: u32 = COMP + 0x400;
const ENABLE: u32 = COMP + 0x500;
const PSEL: u32 = COMP + 0x504;
const REFSEL: u32 = COMP + 0x508;
const EXTREFSEL: u32 = COMP + 0x50C;
const TH: u32 = COMP + 0x530;
const MODE: u32 = COMP + 0x534;
const HYST: u32 = COMP + 0x538;
const POWER: u32 = COMP + 0xFFC;

/// REFSEL.
const VDD: u32 = 4;
const AREF: u32 = 5;
/// MODE.
const NORMAL: u32 = 1;
const HIGH_SPEED: u32 = 2;
const DIFFERENTIAL: u32 = 1 << 8;

/// THUP and THDOWN in TH.
const fn th(up: u32, down: u32) -> u32 {
    up << 8 | down
}

/// Hold `pad` at `millivolts`.
pub fn hold(mcu: &mut Standalone, pad: &str, millivolts: i64) -> SourceId {
    let (net, gnd) = (mcu.pad(pad).unwrap(), mcu.rails.gnd);
    mcu.sim.source_add(net, gnd, Voltage::from_mv(millivolts))
}

pub fn move_to(mcu: &mut Standalone, source: SourceId, millivolts: i64) {
    mcu.sim.source_set(source, Voltage::from_mv(millivolts));
}

/// The events DOWN, UP and CROSS since the last call.
pub fn crossings(mcu: &mut Standalone) -> [u32; 3] {
    [DOWN, UP, CROSS].map(|event| {
        let value = mcu.get(event);
        mcu.set(event, 0);
        value
    })
}

pub const NONE: [u32; 3] = [0; 3];
pub const WENT_DOWN: [u32; 3] = [1, 0, 1];
pub const WENT_UP: [u32; 3] = [0, 1, 1];

/// A chip on 3.2 V with `registers`, whose COMP has started and is ready, with
/// AIN0 at `millivolts`.
fn ready(registers: &[(u32, u32)], millivolts: i64) -> (Standalone, SourceId) {
    let mut mcu = configured(registers);
    let input = hold(&mut mcu, "P0.02", millivolts);
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_us(60));
    assert_eq!(mcu.get(READY), 1);
    (mcu, input)
}

fn configured(registers: &[(u32, u32)]) -> Standalone {
    let mut mcu = idle();
    mcu.volts_set(Voltage::from_mv(3200));
    for &(register, value) in registers {
        mcu.set(register, value);
    }
    mcu.set(ENABLE, 2);
    mcu
}

fn result(mcu: &mut Standalone) -> u32 {
    mcu.set(SAMPLE, 1);
    mcu.get(RESULT)
}

/// Section 6.5.4.1: tCOMP,START is 3 µs, and tINT_REF,START 50 µs with an
/// internal reference. An nRF52840-QIAA-D took 3.4 to 3.8 µs without one.
#[test]
fn the_comparator_is_ready_after_its_start_up_time() {
    let cases = [(VDD, 0, 3_500), (0, 0, 50_000), (1, 0, 50_000), (0, DIFFERENTIAL, 3_500)];
    for (refsel, mode, ns) in cases {
        let mut mcu = configured(&[(REFSEL, refsel), (MODE, mode), (EXTREFSEL, 1)]);
        hold(&mut mcu, "P0.02", 0);
        hold(&mut mcu, "P0.03", 1000);
        mcu.set(INTENSET, 1);
        mcu.set(START, 1);
        wait(&mut mcu, Time::from_ns(ns - 100));
        assert_eq!(mcu.get(READY), 0);
        wait(&mut mcu, Time::from_ns(200));
        assert_eq!(mcu.get(READY), 1);
        assert!(mcu.requested(19));
    }
}

/// Section 6.5.3.17: "VUP = (THUP+1)/64*VREF" and "VDOWN = (THDOWN+1)/64*VREF",
/// here of the 3.2 V of VDD: 1.6 V and 0.8 V. Figure 42 has the VIN- that the
/// output selects.
#[test]
fn a_single_ended_comparator_has_a_threshold_for_each_direction() {
    let (mut mcu, input) = ready(&[(TH, th(31, 15))], 0);
    let steps = [
        (1590, NONE, 0),
        (1610, WENT_UP, 1),
        (1590, NONE, 1),
        (810, NONE, 1),
        (790, WENT_DOWN, 0),
        (810, NONE, 0),
        (1590, NONE, 0),
    ];
    for (millivolts, events, output) in steps {
        move_to(&mut mcu, input, millivolts);
        wait(&mut mcu, Time::from_us(2));
        assert_eq!((crossings(&mut mcu), result(&mut mcu)), (events, output), "{millivolts}");
    }
}

/// Figure 43: a comparator that starts above VUP is ABOVE at READY, and the
/// first event is a DOWN.
#[test]
fn a_comparator_that_starts_above_gives_no_up() {
    let (mut mcu, input) = ready(&[(TH, th(31, 15))], 2000);
    assert_eq!((crossings(&mut mcu), result(&mut mcu)), (NONE, 1));
    move_to(&mut mcu, input, 700);
    wait(&mut mcu, Time::from_us(2));
    assert_eq!(crossings(&mut mcu), WENT_DOWN);
}

/// Section 6.5.3.15: the internal references of 1.2 V, 1.8 V and 2.4 V, and
/// AREF, of which this is half.
#[test]
fn the_ladder_divides_the_selected_reference() {
    for (refsel, threshold) in [(0, 600), (1, 900), (2, 1200), (VDD, 1600), (AREF, 500)] {
        let registers = [(REFSEL, refsel), (EXTREFSEL, 1), (TH, th(31, 31))];
        let mut mcu = configured(&registers);
        hold(&mut mcu, "P0.03", 1000);
        let input = hold(&mut mcu, "P0.02", threshold - 5);
        mcu.set(START, 1);
        wait(&mut mcu, Time::from_us(60));
        assert_eq!(result(&mut mcu), 0);
        move_to(&mut mcu, input, threshold + 5);
        wait(&mut mcu, Time::from_us(2));
        assert_eq!((crossings(&mut mcu), result(&mut mcu)), (WENT_UP, 1), "{refsel}");
    }
}

/// A reference that moves crosses the input too, whichever way.
#[test]
fn a_reference_that_moves_changes_the_output() {
    let mut mcu = configured(&[(REFSEL, AREF), (EXTREFSEL, 7), (TH, th(31, 31))]);
    let reference = hold(&mut mcu, "P0.31", 1000);
    hold(&mut mcu, "P0.02", 750);
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_us(10));
    assert_eq!(result(&mut mcu), 1);
    for (millivolts, events) in [(1400, NONE), (1600, WENT_DOWN), (1550, NONE), (1450, WENT_UP)] {
        move_to(&mut mcu, reference, millivolts);
        wait(&mut mcu, Time::from_us(2));
        assert_eq!(crossings(&mut mcu), events, "{millivolts}");
    }
    let mut mcu = configured(&[(TH, th(31, 31))]);
    hold(&mut mcu, "P0.02", 1500);
    mcu.set(START, 1);
    wait(&mut mcu, Time::from_us(10));
    mcu.volts_set(Voltage::from_mv(2900));
    wait(&mut mcu, Time::from_us(2));
    assert_eq!(crossings(&mut mcu), WENT_UP);
}

/// Section 6.5.1: the output changes where VIN+ crosses VIN-, or half of
/// VDIFFHYST beyond it. VDIFFHYST is 30 mV, typical.
#[test]
fn a_differential_comparator_compares_two_pins() {
    for (hyst, up, down) in [(0, 1000, 1000), (1, 1015, 985)] {
        let registers = [(MODE, DIFFERENTIAL), (EXTREFSEL, 1), (HYST, hyst)];
        let mut mcu = configured(&registers);
        hold(&mut mcu, "P0.03", 1000);
        let input = hold(&mut mcu, "P0.02", 0);
        mcu.set(START, 1);
        wait(&mut mcu, Time::from_us(5));
        let steps = [(up - 2, NONE), (up + 2, WENT_UP), (down + 2, NONE), (down - 2, WENT_DOWN)];
        for (millivolts, events) in steps {
            move_to(&mut mcu, input, millivolts);
            wait(&mut mcu, Time::from_us(2));
            assert_eq!(crossings(&mut mcu), events, "{hyst} {millivolts}");
        }
    }
}

/// Section 6.5.4.1: tPROPDLY is 0.6 µs, 0.2 µs and 0.1 µs, until the output
/// changes. The document has no time for the events, which took 0.5 µs more on
/// an nRF52840-QIAA-D in high-speed mode.
#[test]
fn an_event_comes_half_a_microsecond_after_the_output() {
    for (mode, ns) in [(0, 600), (NORMAL, 200), (HIGH_SPEED, 100)] {
        let (mut mcu, input) = ready(&[(TH, th(31, 31)), (MODE, mode)], 0);
        move_to(&mut mcu, input, 2000);
        wait(&mut mcu, Time::from_ns(ns - 20));
        assert_eq!(result(&mut mcu), 0);
        wait(&mut mcu, Time::from_ns(40));
        assert_eq!(result(&mut mcu), 1);
        wait(&mut mcu, Time::from_ns(400));
        assert_eq!(crossings(&mut mcu), NONE);
        wait(&mut mcu, Time::from_ns(150));
        assert_eq!(crossings(&mut mcu), WENT_UP);
    }
}

/// A pulse that is over within the propagation delay does not reach the output.
#[test]
fn a_pulse_shorter_than_the_delay_gives_no_event() {
    let (mut mcu, input) = ready(&[(TH, th(31, 31))], 0);
    move_to(&mut mcu, input, 2000);
    wait(&mut mcu, Time::from_ns(300));
    move_to(&mut mcu, input, 0);
    wait(&mut mcu, Time::from_us(2));
    assert_eq!((crossings(&mut mcu), result(&mut mcu)), (NONE, 0));
}

/// Section 6.5.3.8: READY_SAMPLE, READY_STOP, DOWN_STOP, UP_STOP and
/// CROSS_STOP.
#[test]
fn the_shortcuts_sample_and_stop() {
    let (mut mcu, _) = ready(&[(TH, th(31, 31)), (SHORTS, 0b11)], 2000);
    assert_eq!(mcu.get(RESULT), 1);
    assert!(mcu.try_set(SAMPLE, 1).is_err(), "it has stopped");
    for (short, first, stops) in [(2, 0, false), (3, 0, true), (4, 0, true), (2, 2000, true)] {
        let (mut mcu, input) = ready(&[(TH, th(31, 31)), (SHORTS, 1 << short)], first);
        move_to(&mut mcu, input, 2000 - first);
        wait(&mut mcu, Time::from_us(2));
        assert_ne!(crossings(&mut mcu), NONE);
        assert_eq!(mcu.try_set(SAMPLE, 1).is_err(), stops, "{short}");
    }
}

/// A STOP ends the events. nrfx's driver has one right after ENABLE too.
#[test]
fn a_stopped_comparator_gives_no_events() {
    let (mut mcu, input) = ready(&[(TH, th(31, 31))], 0);
    mcu.set(STOP, 1);
    mcu.set(STOP, 1);
    move_to(&mut mcu, input, 2000);
    wait(&mut mcu, Time::from_us(5));
    assert_eq!(crossings(&mut mcu), NONE);
    mcu.set(ENABLE, 0);
}

/// Figure 43 has a STOP before a comparator is disabled. On an nRF52840-QIAA-D
/// one without it starts by itself as it is enabled again, and one with it does
/// not.
#[test]
fn a_comparator_disabled_without_a_stop_starts_again_with_enable() {
    for stops in [false, true] {
        let (mut mcu, input) = ready(&[(TH, th(31, 31))], 2000);
        mcu.set(ENABLE, 0);
        if stops {
            mcu.set(STOP, 1);
        }
        mcu.set(READY, 0);
        move_to(&mut mcu, input, 0);
        move_to(&mut mcu, input, 2000);
        wait(&mut mcu, Time::from_us(5));
        assert_eq!((crossings(&mut mcu), mcu.get(READY)), (NONE, 0));
        mcu.set(ENABLE, 2);
        wait(&mut mcu, Time::from_us(5));
        assert_eq!(mcu.get(READY), u32::from(!stops));
        move_to(&mut mcu, input, 0);
        wait(&mut mcu, Time::from_us(2));
        assert_eq!(crossings(&mut mcu), if stops { NONE } else { WENT_DOWN });
    }
    let (mut mcu, _) = ready(&[], 0);
    mcu.set(ENABLE, 0);
    assert!(mcu.try_set(ENABLE, 1).is_err(), "the other comparator");
}

/// An input that nobody drives has no voltage to compare.
#[test]
fn a_floating_input_is_a_finding() {
    let mut mcu = configured(&[(TH, th(31, 31))]);
    mcu.set(START, 1);
    let end = mcu.now() + Time::from_us(10);
    let fault = mcu.advance_to(end).unwrap_err().to_string();
    assert!(fault.contains("a comparator"), "{fault}");
}

/// 4413_679 v1.4 section 3.56: the workaround for erratum 275, after disabling
/// the COMP.
#[test]
fn the_workaround_for_erratum_275_turns_the_comparator_off_and_on() {
    let (mut mcu, _) = ready(&[(TH, th(31, 31))], 0);
    mcu.set(STOP, 1);
    mcu.set(ENABLE, 0);
    mcu.set(POWER, 0);
    mcu.get(POWER);
    mcu.set(POWER, 1);
    assert_eq!([mcu.get(ENABLE), mcu.get(REFSEL), mcu.get(READY)], [0, VDD, 0]);
}

/// Section 6.23.1: "While it is possible to use COMP and SAADC at the same
/// time, selecting the same analog input pin for both modules is not
/// supported."
#[test]
fn the_saadc_cannot_convert_the_input_of_the_comparator() {
    const SAADC: u32 = 0x4000_7000;
    for (input, is_fault) in [(1, true), (3, false)] {
        let (mut mcu, _) = ready(&[], 1000);
        hold(&mut mcu, "P0.04", 1000);
        for (offset, value) in
            [(0x510, input), (0x500, 1), (0x62C, 0x2000_0100), (0x630, 1), (0, 1)]
        {
            mcu.set(SAADC + offset, value);
        }
        // STARTED.
        wait(&mut mcu, Time::from_us(11));
        mcu.set(SAADC + 4, 1);
        let end = mcu.now() + Time::from_us(20);
        assert_eq!(mcu.advance_to(end).is_err(), is_fault, "{input}");
    }
}

/// What the document does not define or allow.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    for (register, value) in [
        (PSEL, 8),
        (REFSEL, 16),
        (EXTREFSEL, 8),
        (TH, 1 << 6),
        (TH, 1 << 14),
        (MODE, 1 << 2),
        (MODE, 1 << 9),
        (HYST, 2),
        (ENABLE, 3),
        (RESULT, 0),
        (START, 1),
    ] {
        assert!(idle().try_set(register, value).is_err(), "{register:#x}");
    }
    for registers in [
        [(REFSEL, 3), (TH, 0)],
        [(REFSEL, 6), (TH, 0)],
        [(MODE, 3), (TH, 0)],
        [(MODE, 0), (TH, th(10, 11))],
    ] {
        let mut mcu = configured(&registers);
        assert!(mcu.try_set(START, 1).is_err(), "{registers:x?}");
    }
    for (register, value) in [(START, 1), (ENABLE, 1), (TH, 1), (PSEL, 1)] {
        let (mut mcu, _) = ready(&[], 0);
        assert!(mcu.try_set(register, value).is_err(), "{register:#x}");
    }
    let mut mcu = configured(&[]);
    mcu.set(START, 1);
    assert!(mcu.try_set(SAMPLE, 1).is_err(), "before READY");
}

/// Section 6.5.3.15: "VREF = internal 2.4 V reference (VDD >= VREF + 0.2 V)".
#[test]
fn an_internal_reference_needs_a_supply_above_it() {
    for (refsel, millivolts) in [(1, 2000), (2, 2600)] {
        let mut mcu = configured(&[(REFSEL, refsel)]);
        hold(&mut mcu, "P0.02", 0);
        mcu.volts_set(Voltage::from_mv(millivolts - 10));
        assert!(mcu.try_set(START, 1).is_err());
        mcu.volts_set(Voltage::from_mv(millivolts + 10));
        mcu.set(START, 1);
    }
}
