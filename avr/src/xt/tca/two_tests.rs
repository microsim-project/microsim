//! What TCA0 of an ATtiny1627 does that that of the tinyAVR 1-series does not.
//! The test bench writes its registers, as the program would, and gives it
//! events by software. Section numbers are DS40002234B's.

use microsim_asm::avr_asm;

use crate::xt::testing::{Bench, SLEEPER, assert_fault};

const CTRLA: u32 = 0xA00;
const CTRLB: u32 = 0xA01;
const CTRLESET: u32 = 0xA05;
const EVCTRL: u32 = 0xA09;
const CNT: u32 = 0xA20;
const PER: u32 = 0xA26;
const CMP0: u32 = 0xA28;

const SWEVENTA: u32 = 0x180;
const CHANNEL0: u32 = 0x190;
const CNTA: u32 = 0x1AE;
const CNTB: u32 = 0x1AF;
/// LUT0 of the CCL, whose output is a level that the bench has on channel 1.
const CCL: u32 = 0x1C0;

const PORTB_DIR: u32 = 0x420;

const ENABLE: u8 = 1 << 0;
const RUNSTDBY: u8 = 1 << 7;

const CNTAEI: u8 = 1 << 0;
const CNTBEI: u8 = 1 << 4;
const UPDOWN_A: u8 = 3 << 1;
const UPDOWN: u8 = 3 << 5;
const RESTART_POSEDGE: u8 = 4 << 5;
const RESTART_ANYEDGE: u8 = 5 << 5;
const RESTART_HIGHLVL: u8 = 6 << 5;

/// An idle chip whose TCA0 counts to 199, and has the events `evctrl`. CNTA is
/// channel 0, which software has, and CNTB is channel 1, which has the level of
/// [`level`].
fn bench(evctrl: u8) -> Bench {
    let mut mcu = Bench::two(SLEEPER);
    mcu.run_for(10);
    mcu.set(&[(CCL + 0x0B, 0xFF), (CCL + 8, 1), (CHANNEL0 + 1, 0x10)]);
    mcu.set(&[(CNTA, 1), (CNTB, 2), (EVCTRL, evctrl)]);
    mcu.put_word(PER, 199);
    mcu
}

/// Have the level on channel 1 be `high`.
fn level(mcu: &mut Bench, high: bool) {
    mcu.put(CCL, high.into()).unwrap();
}

fn start(mcu: &mut Bench) -> u64 {
    mcu.put(CTRLA, ENABLE).unwrap();
    mcu.cycles()
}

/// The counter at each of `cycles` after `start`.
fn counts(mcu: &mut Bench, start: u64, cycles: impl IntoIterator<Item = u64>) -> Vec<u16> {
    let count = |cycle| {
        mcu.run_to(start + cycle);
        mcu.get_word(CNT)
    };
    cycles.into_iter().map(count).collect()
}

/// Section 21.5.9: the three ways to restart the counter by event B, which each
/// have it start from BOTTOM. An event of software is a pulse of a cycle, whose
/// end is an edge too. The level holds the counter.
#[test]
fn an_event_restarts_the_counter() {
    for (action, expected) in [
        (RESTART_POSEDGE, [20, 0, 1, 2]),
        (RESTART_ANYEDGE, [20, 0, 0, 1]),
        (RESTART_HIGHLVL, [20, 0, 1, 2]),
    ] {
        let mut mcu = bench(action | CNTBEI);
        mcu.put(CNTB, 1).unwrap();
        let start = start(&mut mcu);
        mcu.run_to(start + 20);
        mcu.put(SWEVENTA, 1).unwrap();
        assert_eq!(counts(&mut mcu, start, 20..24), expected, "{action:#x}");
    }
}

/// Section 21.5.9: RESTART_HIGHLVL restarts the counter "while the event signal
/// is high". The level takes the time of the synchroniser.
#[test]
fn a_level_holds_the_counter_at_bottom() {
    let mut mcu = bench(RESTART_HIGHLVL | CNTBEI);
    let start = start(&mut mcu);
    mcu.run_to(start + 20);
    level(&mut mcu, true);
    assert_eq!(counts(&mut mcu, start, [22, 23, 30, 40]), [22, 0, 0, 0]);
    level(&mut mcu, false);
    assert_eq!(counts(&mut mcu, start, [50, 51]), [8, 9]);
}

/// Section 21.5.9: with CNTBEI at 0 the event does nothing, nor does it without
/// an action.
#[test]
fn event_b_needs_its_enable_bit_and_an_action() {
    for evctrl in [RESTART_POSEDGE, CNTBEI] {
        let mut mcu = bench(evctrl);
        mcu.put(CNTB, 1).unwrap();
        let start = start(&mut mcu);
        mcu.run_to(start + 20);
        mcu.put(SWEVENTA, 1).unwrap();
        assert_eq!(counts(&mut mcu, start, [30]), [30], "{evctrl:#x}");
    }
}

/// Section 21.5.9: UPDOWN of event B has the counter go "up when low and down
/// when high".
#[test]
fn event_b_controls_the_direction() {
    let mut mcu = bench(UPDOWN | CNTBEI);
    let start = start(&mut mcu);
    mcu.run_to(start + 20);
    level(&mut mcu, true);
    assert_eq!(counts(&mut mcu, start, [22, 23, 30]), [22, 21, 14]);
    level(&mut mcu, false);
    assert_eq!(counts(&mut mcu, start, [32, 33, 40]), [12, 13, 20]);
}

/// Section 21.5.9: with both events UPDOWN counts "the matching events
/// according to the setting for event input A".
#[test]
fn event_b_controls_the_direction_of_counted_events() {
    let mut mcu = bench(UPDOWN | CNTBEI | CNTAEI);
    let start = start(&mut mcu);
    let pulse = |mcu: &mut Bench, count| {
        for _ in 0..count {
            mcu.put(SWEVENTA, 1).unwrap();
            mcu.run_for(4);
        }
        mcu.get_word(CNT)
    };
    assert_eq!(pulse(&mut mcu, 5), 5);
    level(&mut mcu, true);
    mcu.run_to(start + 50);
    assert_eq!(pulse(&mut mcu, 3), 2);
}

/// Section 21.3.4: "if both EVACTA and EVACTB are configured to control the
/// count direction, the event signals will be OR'ed".
#[test]
fn two_directions_are_ored() {
    for (first, second, is_down) in
        [(false, false, false), (false, true, true), (true, false, true), (true, true, true)]
    {
        let mut mcu = bench(UPDOWN | CNTBEI | UPDOWN_A | CNTAEI);
        level(&mut mcu, true);
        mcu.set(&[(CNTA, if first { 2 } else { 3 }), (CNTB, if second { 2 } else { 3 })]);
        mcu.put_word(CNT, 100);
        mcu.run_for(5);
        let start = start(&mut mcu);
        let expected = if is_down { 90 } else { 110 };
        assert_eq!(counts(&mut mcu, start, [10]), [expected], "{first} {second}");
    }
}

/// Section 21.5.9.
#[test]
fn a_reserved_action_faults() {
    let second = [1, 2, 7].map(|action| action << 5 | CNTBEI);
    let first = [4, 5, 6, 7].map(|action| action << 1 | CNTAEI);
    for evctrl in second.into_iter().chain(first) {
        let fault = Bench::two(SLEEPER).put(EVCTRL, evctrl).unwrap_err();
        assert_fault(&fault, "TCA0", "a reserved event action");
    }
}

/// A restart has the period of the waveforms start again with it.
#[test]
fn an_event_restarts_the_waveforms() {
    let mut mcu = bench(RESTART_POSEDGE | CNTBEI);
    mcu.put_word(PER, 19);
    mcu.put_word(CMP0, 5);
    mcu.set(&[(CNTB, 1), (PORTB_DIR, 1), (CTRLB, 0x13)]);
    let start = start(&mut mcu);
    mcu.run_to(start + 30);
    mcu.put(SWEVENTA, 1).unwrap();
    mcu.run_to(start + 60);
    // Without the event the next pulse is from 41 to 46.
    let edges = mcu.edges_after("PB0", start);
    assert_eq!(edges, [1, 6, 21, 26, 32, 37, 52, 57]);
}

/// Sections 21.3.6 and 21.5.1: the timer goes on in standby mode with RUNSTDBY,
/// and no timer does in power-down mode.
#[test]
fn runstdby_has_the_timer_run_in_standby_mode() {
    let standby = avr_asm!(mcu = "attiny1627", "ldi r16, 3\n sts 0x50, r16\n sleep\n rjmp .-2");
    let down = avr_asm!(mcu = "attiny1627", "ldi r16, 5\n sts 0x50, r16\n sleep\n rjmp .-2");
    for (program, ctrla, goes_on) in [
        (standby, RUNSTDBY | ENABLE, true),
        (standby, ENABLE, false),
        (down, RUNSTDBY | ENABLE, false),
    ] {
        let mut mcu = Bench::two(program);
        mcu.put_word(PER, 0xFFFF);
        mcu.put(CTRLA, ctrla).unwrap();
        mcu.run_for(400);
        assert!(mcu.sleeps());
        let before = mcu.get_word(CNT);
        mcu.run_for(100);
        let counted = mcu.get_word(CNT) - before;
        assert_eq!(counted, if goes_on { 100 } else { 0 }, "{ctrla:#x}");
    }
}

/// DS80000902F section 2.6.1: a RESTART sets the direction to up, as in the
/// other tinyAVRs.
#[test]
fn a_restart_resets_the_direction() {
    let mut mcu = bench(0);
    mcu.put(CTRLESET, 1).unwrap();
    assert_eq!(mcu.get(CTRLESET) & 1, 1);
    mcu.put(CTRLESET, 2 << 2).unwrap();
    assert_eq!(mcu.get(CTRLESET) & 1, 0);
}
