//! What TCB0 of an ATtiny1614 counts, measures and puts on its pin. The test
//! bench writes its registers, as the program would, and gives it the events of
//! the pin PA1. Section numbers are DS40002204A's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{High, Low};

use crate::xt::errata::Erratum;
use crate::xt::testing::{Bench, assert_fault};

const CTRLA: u32 = 0xA40;
const CTRLB: u32 = 0xA41;
const EVCTRL: u32 = 0xA44;
const INTCTRL: u32 = 0xA45;
const INTFLAGS: u32 = 0xA46;
const STATUS: u32 = 0xA47;
const CNT: u32 = 0xA4A;
const CCMP: u32 = 0xA4C;
/// From a register of TCB0 to that of TCB1.
const TCB1: u32 = 0x10;

const TCA_CTRLA: u32 = 0xA00;
const TCA_EVCTRL: u32 = 0xA09;
const TCA_CNT: u32 = 0xA20;
const TCA_PER: u32 = 0xA26;
const ASYNCCH0: u32 = 0x182;
const SYNCCH0: u32 = 0x18A;
const ASYNCUSER0: u32 = 0x192;
const SYNCUSER0: u32 = 0x1A2;
const PORTMUX_CTRLD: u32 = 0x203;
const PORTA_DIR: u32 = 0x400;

const RUNSTDBY: u8 = 1 << 6;
const SYNCUPD: u8 = 1 << 4;
const CLKDIV2: u8 = 1 << 1;
const CLKTCA: u8 = 2 << 1;
const ENABLE: u8 = 1 << 0;

const PERIODIC: u8 = 0;
const TIMEOUT: u8 = 1;
const CAPTURE: u8 = 2;
const FRQ: u8 = 3;
const PW: u8 = 4;
const FRQPW: u8 = 5;
const SINGLE: u8 = 6;
const PWM8: u8 = 7;
const CCMPEN: u8 = 1 << 4;
const CCMPINIT: u8 = 1 << 5;
const ASYNC: u8 = 1 << 6;

const CAPTEI: u8 = 1 << 0;
const EDGE: u8 = 1 << 4;
const FILTER: u8 = 1 << 6;

const EVENT: &str = "PA1";
const WO: &str = "PA5";

const IDLE: &[u8] = avr_asm!(mcu = "attiny1614", "rjmp .-2");

fn put16(mcu: &mut Bench, addr: u32, value: u16) {
    let [low, high] = value.to_le_bytes();
    mcu.put(addr, low).unwrap();
    mcu.put(addr + 1, high).unwrap();
}

fn get16(mcu: &mut Bench, addr: u32) -> u16 {
    u16::from_le_bytes([mcu.get(addr), mcu.get(addr + 1)])
}

/// An idle chip whose TCB0 is set up but not on, and gets the level of PA1,
/// which is low. PA5 is an output.
fn bench(ctrlb: u8, compare: u16, evctrl: u8) -> Bench {
    set_up(Bench::new(IDLE), ctrlb, compare, evctrl)
}

fn set_up(mut mcu: Bench, ctrlb: u8, compare: u16, evctrl: u8) -> Bench {
    mcu.pin(EVENT, Low);
    mcu.run_for(10);
    mcu.put(PORTA_DIR, 1 << 5).unwrap();
    mcu.put(ASYNCCH0, 0x0B).unwrap();
    mcu.put(ASYNCUSER0, 3).unwrap();
    mcu.put(CTRLB, ctrlb).unwrap();
    mcu.put(EVCTRL, evctrl).unwrap();
    put16(&mut mcu, CCMP, compare);
    mcu.run_for(10);
    mcu
}

/// Start the timer with `ctrla` and ENABLE, and return the cycle.
fn start(mcu: &mut Bench, ctrla: u8) -> u64 {
    mcu.put(CTRLA, ctrla | ENABLE).unwrap();
    mcu.cycles()
}

/// Have PA1 change at each of `cycles`, counted from `start`, first to high.
fn events(mcu: &mut Bench, start: u64, cycles: &[u64]) {
    for (at, cycle) in cycles.iter().enumerate() {
        mcu.pin_at(EVENT, if at % 2 == 0 { High } else { Low }, start + cycle);
    }
}

/// When the pin `name` changed since the cycle `start`, in cycles from there.
fn edges(mcu: &Bench, name: &str, start: u64) -> Vec<u64> {
    let edges = mcu.edges(name).into_iter();
    edges.filter_map(|edge| edge.checked_sub(start)).filter(|&edge| edge > 0).collect()
}

/// What `addr` has at each of `cycles`, counted from `start`.
fn at(mcu: &mut Bench, addr: u32, start: u64, cycles: &[u64]) -> Vec<u16> {
    let get = |cycle| {
        mcu.run_to(start + cycle);
        if addr == INTFLAGS { mcu.get(addr).into() } else { get16(mcu, addr) }
    };
    cycles.iter().copied().map(get).collect()
}

/// Section 21.3.3.1.1: the counter "counts to the capture value and restarts
/// from BOTTOM", with a CAPT flag, which a one clears.
#[test]
fn periodic_mode_counts_to_the_compare_value() {
    let mut mcu = bench(PERIODIC, 5, 0);
    let start = start(&mut mcu, 0);
    assert_eq!(at(&mut mcu, CNT, start, &[0, 2, 4]), [0, 2, 4]);
    assert_eq!(mcu.get(INTFLAGS), 0);
    assert_eq!(at(&mut mcu, CNT, start, &[6, 8, 10, 12]), [0, 2, 4, 0]);
    assert_eq!(mcu.get(INTFLAGS), 1);
    mcu.put(INTFLAGS, 1).unwrap();
    assert_eq!(mcu.get(INTFLAGS), 0);
    assert_eq!(mcu.get(STATUS), 1);
}

/// Section 21.3.3.1.1: a counter above the compare value counts to MAX first.
#[test]
fn periodic_mode_wraps_at_max_above_the_compare_value() {
    let mut mcu = bench(PERIODIC, 5, 0);
    put16(&mut mcu, CNT, 0xFFFC);
    let start = start(&mut mcu, 0);
    assert_eq!(at(&mut mcu, CNT, start, &[2, 4, 6]), [0xFFFE, 0, 2]);
    assert_eq!(mcu.get(INTFLAGS), 0);
}

/// Section 21.5.1: CLKSEL selects CLK_PER, half of it, or the clock of TCA0.
#[test]
fn clksel_selects_the_clock() {
    let mut mcu = bench(PERIODIC, 0xFFFF, 0);
    let from = start(&mut mcu, CLKDIV2);
    assert_eq!(at(&mut mcu, CNT, from, &[0, 2, 4, 20]), [0, 1, 2, 10]);

    let mut mcu = bench(PERIODIC, 0xFFFF, 0);
    mcu.put(TCA_CTRLA, 3 << 1 | 1).unwrap();
    let from = start(&mut mcu, CLKTCA);
    assert_eq!(at(&mut mcu, CNT, from, &[6, 8, 78, 80]), [0, 1, 9, 10]);
    // It stands still with TCA0.
    mcu.put(TCA_CTRLA, 3 << 1).unwrap();
    assert_eq!(at(&mut mcu, CNT, from, &[200]), [10]);
}

/// Section 21.3.3.1.2: an event starts the counter from BOTTOM and the next
/// edge stops it. CAPT is set if it comes to TOP before that.
#[test]
fn timeout_mode_flags_an_event_that_takes_too_long() {
    for (compare, flag) in [(5, 1), (100, 0)] {
        let mut mcu = bench(TIMEOUT, compare, CAPTEI);
        let start = start(&mut mcu, 0);
        events(&mut mcu, start, &[20, 30]);
        assert_eq!(at(&mut mcu, CNT, start, &[20]), [0]);
        assert_eq!(mcu.get(STATUS), 0);
        assert_eq!(at(&mut mcu, CNT, start, &[24, 28]), [1, 5]);
        assert_eq!((mcu.get(STATUS), mcu.get(INTFLAGS)), (1, 0));
        assert_eq!(at(&mut mcu, INTFLAGS, start, &[30]), [flag]);
        assert_eq!(at(&mut mcu, CNT, start, &[40, 60]), [9, 9]);
        assert_eq!(mcu.get(STATUS), 0);
    }
}

/// Section 21.3.3.1.3: an event has CNT copied to CCMP, and CAPT set. The
/// counter goes on. Section 21.3.3.2: it takes "two to three" cycles.
#[test]
fn capture_mode_captures_the_counter() {
    let mut mcu = bench(CAPTURE, 0, CAPTEI);
    let start = start(&mut mcu, 0);
    events(&mut mcu, start, &[20, 40]);
    assert_eq!(at(&mut mcu, INTFLAGS, start, &[22, 24]), [0, 1]);
    assert_eq!(at(&mut mcu, CCMP, start, &[50]), [22]);
    assert_eq!(get16(&mut mcu, CNT), 50);
}

/// DS80000886C section 2.8.2: a read of CCMPH clears CAPT, where section
/// 21.3.3.1.3 has a read of CCMPL do so.
#[test]
fn a_read_of_the_high_byte_of_a_capture_clears_its_flag() {
    let mut mcu = bench(CAPTURE, 0, CAPTEI);
    let start = start(&mut mcu, 0);
    events(&mut mcu, start, &[20]);
    mcu.run_to(start + 30);
    mcu.get(CCMP);
    assert_eq!(mcu.get(INTFLAGS), 1);
    mcu.get(CCMP + 1);
    assert_eq!(mcu.get(INTFLAGS), 0);
}

/// DS40002205A section 21.3.3.1.3: the flag is cleared "after the low byte of
/// the Compare/Capture (TCBn.CCMP) register has been read".
#[test]
fn without_the_erratum_a_read_of_the_low_byte_clears_the_flag() {
    let mcu = Bench::without(Erratum::TcbCaptureHigh, IDLE);
    let mut mcu = set_up(mcu, CAPTURE, 0, CAPTEI);
    let start = start(&mut mcu, 0);
    events(&mut mcu, start, &[20]);
    mcu.run_to(start + 30);
    assert_eq!(mcu.get(INTFLAGS), 1);
    mcu.get(CCMP);
    assert_eq!(mcu.get(INTFLAGS), 0);
}

/// Section 21.3.3.1.6 with CLKDIV2: pulses of 40 cycles, 100 apart, are 20 of
/// 50 counts.
#[test]
fn without_the_erratum_frqpw_measures_with_a_prescaled_clock() {
    let mcu = Bench::without(Erratum::TcbPrescaledClock, IDLE);
    let mut mcu = set_up(mcu, FRQPW, 0, CAPTEI);
    let start = start(&mut mcu, CLKDIV2);
    events(&mut mcu, start, &[20, 60, 120]);
    mcu.run_to(start + 200);
    assert_eq!(mcu.get(INTFLAGS), 1);
    assert_eq!([get16(&mut mcu, CCMP), get16(&mut mcu, CNT)], [20, 50]);
}

/// Section 21.3.3.1.4: each rising edge captures the counter and restarts it.
/// Section 21.5.3: with EDGE each falling edge does. Both come 40 cycles apart.
/// In Microchip's simulator too the capture is one below that.
#[test]
fn frequency_mode_measures_between_two_edges_of_a_kind() {
    for edge in [0, EDGE] {
        let mut mcu = bench(FRQ, 0, CAPTEI | edge);
        let start = start(&mut mcu, 0);
        events(&mut mcu, start, &[20, 30, 60, 70]);
        mcu.run_to(start + 50);
        mcu.get(CCMP + 1);
        assert_eq!(at(&mut mcu, CCMP, start, &[80]), [39]);
    }
}

/// Section 21.3.3.1.5: the counter restarts "on a positive edge", and is
/// captured "on the next falling edge".
#[test]
fn pulse_width_mode_measures_a_pulse() {
    for (edge, pulse) in [(0, 29), (EDGE, 9)] {
        let mut mcu = bench(PW, 0, CAPTEI | edge);
        let start = start(&mut mcu, 0);
        events(&mut mcu, start, &[20, 50, 60]);
        assert_eq!(at(&mut mcu, CCMP, start, &[80]), [pulse]);
        assert_eq!(get16(&mut mcu, CNT), if edge == 0 { 17 } else { 27 });
    }
}

/// Section 21.3.3.1.6: the counter runs from the first rising edge to the
/// second, and is captured at the falling edge between them. Then nothing
/// happens until CCMP is read.
#[test]
fn frequency_and_pulse_width_mode_measures_both() {
    let mut mcu = bench(FRQPW, 0, CAPTEI);
    let start = start(&mut mcu, 0);
    events(&mut mcu, start, &[20, 50, 80, 90, 100, 110, 200, 220, 260]);
    assert_eq!(at(&mut mcu, INTFLAGS, start, &[70, 150]), [0, 1]);
    assert_eq!((get16(&mut mcu, CNT), mcu.get(STATUS)), (59, 0));
    assert_eq!(get16(&mut mcu, CCMP), 29);
    assert_eq!(mcu.get(INTFLAGS), 0);
    mcu.run_to(start + 270);
    assert_eq!((get16(&mut mcu, CNT), get16(&mut mcu, CCMP)), (59, 19));
}

/// Section 21.3.3.3: the noise canceller needs an event to be stable for four
/// samples, and delays it by four cycles.
#[test]
fn the_noise_canceller_drops_short_events() {
    let mut mcu = bench(CAPTURE, 0, CAPTEI | FILTER);
    let start = start(&mut mcu, 0);
    events(&mut mcu, start, &[20, 23, 40, 44]);
    assert_eq!(at(&mut mcu, INTFLAGS, start, &[38, 46, 48]), [0, 0, 1]);
    assert_eq!(get16(&mut mcu, CCMP), 46);
}

/// Section 21.3.3.1.7: an event starts the counter, with the output high until
/// it is at TOP. Another event before that "will be ignored".
#[test]
fn single_shot_mode_makes_a_pulse_of_each_event() {
    let mut mcu = bench(SINGLE | CCMPEN, 10, CAPTEI);
    put16(&mut mcu, CNT, 10);
    let start = start(&mut mcu, 0);
    events(&mut mcu, start, &[20, 24, 28, 30, 60, 80]);
    mcu.run_to(start + 26);
    assert_eq!(mcu.get(STATUS), 1);
    mcu.run_to(start + 50);
    assert_eq!((mcu.get(STATUS), mcu.get(INTFLAGS)), (0, 1));
    mcu.run_to(start + 100);
    assert_eq!(edges(&mcu, WO, start), [23, 34, 63, 74]);
}

/// Section 21.3.3.1.7: "The counter will start counting as soon as the module
/// is enabled, even without triggering an event."
#[test]
fn single_shot_mode_starts_with_a_pulse() {
    let mut mcu = bench(SINGLE | CCMPEN, 5, CAPTEI);
    let start = start(&mut mcu, 0);
    mcu.run_to(start + 30);
    assert_eq!(edges(&mcu, WO, start), [1, 6]);
    assert_eq!(mcu.get(INTFLAGS), 1);
}

/// Section 21.3.3.1.7: with ASYNC "an edge on the event will immediately cause
/// the output signal to be set". The counter starts as it does without.
#[test]
fn async_sets_the_output_with_the_event() {
    let mut mcu = bench(SINGLE | CCMPEN | ASYNC, 5, CAPTEI);
    put16(&mut mcu, CNT, 5);
    let start = start(&mut mcu, 0);
    let time = mcu.time_of_cycle(start + 20) + Time::from_ns(70);
    mcu.pin_from(EVENT, High, time);
    mcu.run_to(start + 22);
    assert_eq!(mcu.changed(WO), time);
    mcu.run_to(start + 40);
    assert_eq!(edges(&mcu, WO, start), [21, 29]);
}

/// Section 21.3.3.1.8: "CCMPH is the number of cycles for which the output will
/// be driven high. CCMPL+1 is the period of the output pulse."
#[test]
fn pwm_mode_has_a_period_and_a_duty_cycle() {
    for (compare, expected) in
        [(0x0309, vec![1, 4, 11, 14, 21, 24]), (0x0009, vec![]), (0x0A09, vec![1])]
    {
        let mut mcu = bench(PWM8 | CCMPEN, compare, 0);
        let start = start(&mut mcu, 0);
        mcu.run_to(start + 30);
        assert_eq!(edges(&mcu, WO, start), expected, "{compare:#x}");
        assert_eq!(mcu.get(INTFLAGS), 1);
    }
}

/// Section 21.5.2: in the other modes CCMPINIT is the level of the pin, which
/// CCMPEN gives to the timer.
#[test]
fn ccmpinit_is_the_level_of_the_pin_in_other_modes() {
    let mut mcu = bench(PERIODIC | CCMPINIT, 5, 0);
    mcu.run_for(4);
    assert_eq!(mcu.level(WO).bit(), Some(false));
    mcu.put(CTRLB, CCMPINIT | CCMPEN).unwrap();
    mcu.run_for(4);
    assert_eq!(mcu.level(WO).bit(), Some(true));
    mcu.put(CTRLB, CCMPEN).unwrap();
    mcu.run_for(4);
    assert_eq!(mcu.level(WO).bit(), Some(false));
}

/// Table 5-1 has the pins. Section 15.3.4: PORTMUX.CTRLD selects the other pin
/// of each TCB, which is one of PORTC. The ATtiny1614 does not have that.
#[test]
fn each_timer_has_its_pin() {
    for (portmux, register, pin) in [(2, 0, "PA5"), (1, TCB1, "PA3")] {
        let mut mcu = Bench::new(IDLE);
        mcu.run_for(10);
        mcu.put(PORTMUX_CTRLD, portmux).unwrap();
        mcu.put(PORTA_DIR, 1 << 5 | 1 << 3).unwrap();
        put16(&mut mcu, register + CCMP, 0x0509);
        mcu.put(register + CTRLB, PWM8 | CCMPEN).unwrap();
        let start = mcu.cycles();
        mcu.put(register + CTRLA, ENABLE).unwrap();
        mcu.run_for(20);
        assert_eq!(edges(&mcu, pin, start), [1, 6, 11, 16], "{pin}");
    }
}

/// Table 7-2: the vectors 13 and 14. Section 21.5.4: CAPT enables them.
#[test]
fn a_capture_requests_an_interrupt() {
    for register in [0, TCB1] {
        let mut mcu = Bench::new(avr_asm!(
            mcu = "attiny1614",
            "
            jmp start
            .rept 12
            jmp other
            .endr
            ldi r20, 13
            rjmp other
            ldi r20, 14
            rjmp other
        start:
            sei
        other:
            rjmp .-2
            "
        ));
        put16(&mut mcu, register + CCMP, 20);
        mcu.put(register + INTCTRL, 1).unwrap();
        mcu.run_for(20);
        mcu.put(register + CTRLA, ENABLE).unwrap();
        mcu.run_for(10);
        assert_eq!(mcu.r(20), 0);
        mcu.run_for(30);
        assert_eq!(mcu.r(20), if register == 0 { 13 } else { 14 });
    }
}

/// Section 21.3.4: CAPT is an event. Here TCA0 counts it.
#[test]
fn a_capture_is_an_event() {
    let mut mcu = bench(PERIODIC, 9, 0);
    mcu.put(SYNCCH0, 1).unwrap();
    mcu.put(SYNCUSER0, 1).unwrap();
    mcu.put(TCA_EVCTRL, 1).unwrap();
    mcu.put(TCA_CTRLA, 1).unwrap();
    start(&mut mcu, 0);
    mcu.run_for(56);
    assert_eq!(get16(&mut mcu, TCA_CNT), 5);
}

/// Section 21.5.1: with SYNCUPD the counter "will restart whenever TCAn is
/// restarted or overflows". DS80000886C section 2.8.4: not when it is
/// restarted by the command.
#[test]
fn syncupd_restarts_the_counter_with_tca0() {
    for (syncupd, most) in [(0, 60), (SYNCUPD, 8)] {
        let mut mcu = bench(PERIODIC, 1000, 0);
        put16(&mut mcu, TCA_PER, 9);
        let start = start(&mut mcu, syncupd);
        mcu.put(TCA_CTRLA, 1).unwrap();
        let cycles: Vec<u64> = (0..=60).step_by(2).collect();
        assert_eq!(at(&mut mcu, CNT, start, &cycles).into_iter().max(), Some(most));
    }
    let mut mcu = bench(PERIODIC, 1000, 0);
    let start = start(&mut mcu, SYNCUPD);
    mcu.put(TCA_CTRLA, 1).unwrap();
    mcu.run_to(start + 20);
    mcu.put(0xA05, 2 << 2).unwrap();
    assert_eq!(at(&mut mcu, CNT, start, &[30]), [30]);
}

/// Table 11-1 and section 21.3.6: the timer runs in idle mode, and in standby
/// mode with RUNSTDBY.
#[test]
fn the_timer_runs_in_standby_mode_if_it_is_told_to() {
    for (mode, ctrla, runs) in [(0u8, 0, true), (1, 0, false), (1, RUNSTDBY, true)] {
        let mut mcu = Bench::new(avr_asm!(
            mcu = "attiny1614",
            "lds r16, 0x1C\n sts 0x50, r16\n sleep\n rjmp .-2"
        ));
        mcu.put(0x1C, mode << 1 | 1).unwrap();
        put16(&mut mcu, CCMP, 0xFFFF);
        mcu.put(CTRLA, ctrla | ENABLE).unwrap();
        mcu.run_for(500);
        assert!(mcu.sleeps());
        assert_eq!(get16(&mut mcu, CNT) > 400, runs, "{mode} {ctrla}");
    }
}

/// An interrupt of a timer that runs in standby mode wakes the chip.
#[test]
fn a_timer_wakes_the_chip_from_standby_mode() {
    let mut mcu = Bench::new(avr_asm!(
        mcu = "attiny1614",
        "
        jmp start
        .org 52
        reti
    start:
        sei
        ldi r16, 3
        sts 0x50, r16
        sleep
        ldi r20, 1
        rjmp .-2
        "
    ));
    put16(&mut mcu, CCMP, 1000);
    mcu.put(INTCTRL, 1).unwrap();
    mcu.put(CTRLA, RUNSTDBY | ENABLE).unwrap();
    mcu.run_for(900);
    assert!(mcu.sleeps());
    mcu.run_for(200);
    assert_eq!(mcu.r(20), 1);
}

/// An event that no edge of the clock sees.
#[test]
fn an_event_between_two_edges_is_a_finding() {
    let mut mcu = bench(CAPTURE, 0, CAPTEI);
    let start = start(&mut mcu, 0);
    let time = mcu.time_of_cycle(start + 20);
    mcu.pin_from(EVENT, High, time + Time::from_ns(50));
    mcu.pin_from(EVENT, Low, time + Time::from_ns(150));
    assert!(matches!(mcu.fault(), ComponentFault::Finding { .. }));
}

/// DS80000886C section 2.8.1: an event has to be longer than the clock that
/// CLKSEL selects in the modes TIMEOUT, FRQ and PW.
#[test]
fn an_event_shorter_than_the_selected_clock_faults() {
    for mode in [TIMEOUT, FRQ, PW] {
        let mut mcu = bench(mode, 100, CAPTEI);
        let from = start(&mut mcu, CLKDIV2);
        events(&mut mcu, from, &[20, 22, 40, 41]);
        mcu.run_to(from + 38);
        assert_fault(&mcu.fault(), "TCB0", "shorter than the clock");
    }
}

#[test]
fn what_no_document_settles_faults() {
    let refused =
        |ctrlb, evctrl, ctrla| bench(ctrlb, 5, evctrl).put(CTRLA, ctrla | ENABLE).unwrap_err();
    assert_fault(&refused(PERIODIC, 0, 3 << 1), "TCB0", "reserved clock");
    assert_fault(&refused(FRQPW, 0, CLKDIV2), "TCB0", "FRQPW");
    assert_fault(&refused(SINGLE, 0, SYNCUPD), "TCB0", "SYNCUPD");
    assert_fault(&refused(PERIODIC, 0, SYNCUPD | CLKDIV2), "TCB0", "SYNCUPD");
    assert_fault(&refused(SINGLE | ASYNC, CAPTEI | FILTER, 0), "TCB0", "noise canceller");

    // Section 21.5.2 warns of a change of the mode while the timer runs.
    let mut mcu = bench(PWM8 | CCMPEN, 5, 0);
    start(&mut mcu, 0);
    assert_fault(&mcu.put(CTRLB, SINGLE).unwrap_err(), "TCB0", "CNTMODE");

    let mut mcu = bench(PERIODIC, 5, 0);
    mcu.put(TCA_EVCTRL, 1).unwrap();
    mcu.put(TCA_CTRLA, 1).unwrap();
    assert_fault(&mcu.put(CTRLA, CLKTCA | ENABLE).unwrap_err(), "TCB0", "counts events");

    let mut mcu =
        Bench::new(avr_asm!(mcu = "attiny1614", "ldi r16, 3\n sts 0x50, r16\n sleep\n rjmp .-2"));
    mcu.put(CTRLA, RUNSTDBY | CLKTCA | ENABLE).unwrap();
    assert_fault(&mcu.fault(), "TCB0", "standby");
}
