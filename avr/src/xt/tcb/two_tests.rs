//! What the TCBs of an ATtiny1627 do that those of the tinyAVR 1-series do not.
//! The test bench writes their registers, as the program would, and gives them
//! the events of the pin PA1. Section numbers are DS40002234B's.

use microsim_asm::avr_asm;
use microsim_core::sim::Time;
use microsim_core::sim::net::Drive::{High, Low};
use microsim_core::sim::net::Level;

use crate::xt::testing::{Bench, SLEEPER, assert_fault};

const TCB0: u32 = 0xA80;
const TCB1: u32 = 0xA90;
/// From the registers of a TCB to one of them.
const CTRLA: u32 = 0x0;
const CTRLB: u32 = 0x1;
const EVCTRL: u32 = 0x4;
const INTCTRL: u32 = 0x5;
const INTFLAGS: u32 = 0x6;
const STATUS: u32 = 0x7;
const CNT: u32 = 0xA;
const CCMP: u32 = 0xC;

const TCA_CTRLA: u32 = 0xA00;
const TCA_CTRLESET: u32 = 0xA05;

const SWEVENTA: u32 = 0x180;
const CHANNEL0: u32 = 0x190;
const TCB0_CAPT: u32 = 0x1B0;
const TCB0_COUNT: u32 = 0x1B1;
const TCB1_CAPT: u32 = 0x1B2;
const TCB1_COUNT: u32 = 0x1B3;
const PA1: u8 = 0x41;

const PORTA_DIR: u32 = 0x400;

const RUNSTDBY: u8 = 1 << 6;
const CASCADE: u8 = 1 << 5;
const SYNCUPD: u8 = 1 << 4;
const CLKDIV2: u8 = 1 << 1;
const CLKTCA: u8 = 2 << 1;
const EVENT: u8 = 7 << 1;
const ENABLE: u8 = 1 << 0;

const PERIODIC: u8 = 0;
const TIMEOUT: u8 = 1;
const CAPTURE: u8 = 2;
const FRQ: u8 = 3;
const FRQPW: u8 = 5;
const SINGLE: u8 = 6;
const PWM8: u8 = 7;
const CCMPEN: u8 = 1 << 4;
const ASYNC: u8 = 1 << 6;

const CAPTEI: u8 = 1 << 0;
const EDGE: u8 = 1 << 4;

const CAPT: u8 = 1 << 0;
const OVF: u8 = 1 << 1;

/// The pin of TCB0's WO.
const WO: &str = "PA5";

/// An idle chip whose TCB0 is set up but not on, and gets the level of PA1,
/// which is low. PA5 is an output.
fn bench(ctrlb: u8, compare: u16, evctrl: u8) -> Bench {
    let mut mcu = Bench::two(SLEEPER);
    mcu.pin("PA1", Low);
    mcu.run_for(10);
    mcu.set(&[(PORTA_DIR, 1 << 5), (CHANNEL0, PA1), (TCB0_CAPT, 1)]);
    mcu.set(&[(TCB0 + CTRLB, ctrlb), (TCB0 + EVCTRL, evctrl)]);
    mcu.put_word(TCB0 + CCMP, compare);
    mcu.run_for(10);
    mcu
}

/// Start TCB0 with `ctrla` and ENABLE, and return the cycle.
fn start(mcu: &mut Bench, ctrla: u8) -> u64 {
    mcu.put(TCB0 + CTRLA, ctrla | ENABLE).unwrap();
    mcu.cycles()
}

/// Have PA1 change at each of `cycles`, counted from `start`, first to high.
fn events(mcu: &mut Bench, start: u64, cycles: &[u64]) {
    for (at, cycle) in cycles.iter().enumerate() {
        mcu.pin_at("PA1", if at % 2 == 0 { High } else { Low }, start + cycle);
    }
}

/// The cycles after `start`, up to `end`, in which INTFLAGS of TCB0 got another
/// value, with that.
fn flags(mcu: &mut Bench, start: u64, end: u64) -> Vec<(u64, u8)> {
    let mut changes = Vec::new();
    let mut last = mcu.get(TCB0 + INTFLAGS);
    for cycle in 1..=end {
        mcu.run_to(start + cycle);
        let flags = mcu.get(TCB0 + INTFLAGS);
        if std::mem::replace(&mut last, flags) != flags {
            changes.push((cycle, flags));
        }
    }
    changes
}

/// Table 22-6: CAPT is set in 8-bit PWM mode as the counter reaches CCMPH,
/// where the tinyAVR 1-series has it reach TOP. Figure 22-10 has OVF there,
/// which the text has after MAX. In Microchip's simulator it is set after TOP.
#[test]
fn pwm_mode_sets_capt_after_the_pulse_and_ovf_after_the_period() {
    for (compare, expected) in [
        (0x0409, &[(5, CAPT), (10, CAPT | OVF)][..]),
        (0x0009, &[(1, CAPT), (10, CAPT | OVF)]),
        (0x0909, &[(10, CAPT | OVF)]),
        // The counter does not get to CCMPH.
        (0x0C09, &[(10, OVF)]),
    ] {
        let mut mcu = bench(PWM8, compare, 0);
        let start = start(&mut mcu, 0);
        assert_eq!(flags(&mut mcu, start, 30), expected, "{compare:#06x}");
    }
}

/// Section 22.3.3.1.1: with TOP below the counter it counts to MAX, and OVF is
/// set as it starts again from BOTTOM. A one clears each flag.
#[test]
fn periodic_mode_sets_ovf_after_max() {
    for (compare, expected) in
        [(5, &[(4, OVF), (10, CAPT | OVF)][..]), (0xFFFF, &[(4, CAPT | OVF)])]
    {
        let mut mcu = bench(PERIODIC, compare, 0);
        mcu.put_word(TCB0 + CNT, 0xFFFC);
        let start = start(&mut mcu, 0);
        assert_eq!(flags(&mut mcu, start, 14), expected, "{compare:#06x}");
        mcu.put(TCB0 + INTFLAGS, OVF).unwrap();
        assert_eq!(mcu.get(TCB0 + INTFLAGS), CAPT);
        mcu.put(TCB0 + INTFLAGS, CAPT).unwrap();
        assert_eq!(mcu.get(TCB0 + INTFLAGS), 0);
    }
}

/// Section 22.3.3.1.3: the counter of input capture goes from BOTTOM to MAX,
/// with OVF at the end.
#[test]
fn capture_mode_sets_ovf_after_max() {
    let mut mcu = bench(CAPTURE, 0, CAPTEI);
    mcu.put_word(TCB0 + CNT, 0xFFF0);
    let start = start(&mut mcu, 0);
    assert_eq!(flags(&mut mcu, start, 40), [(16, OVF)]);
}

/// Sections 22.3.5 and 22.5.4: each flag has an enable bit, and table 8-3 gives
/// both the vector 13.
#[test]
fn either_flag_requests_the_interrupt() {
    let program = avr_asm!(
        mcu = "attiny1627",
        "rjmp start\n .org 0x34\n inc r20\n ldi r16, 3\n sts 0xA86, r16\n reti
        start: clr r20\n sei\n rjmp .-2"
    );
    for (enabled, count, expected) in
        [(CAPT, 0, 1), (OVF, 0xFFF0, 1), (CAPT, 0xFFF0, 0), (OVF, 0, 0)]
    {
        let mut mcu = Bench::two(program);
        mcu.run_for(10);
        mcu.put_word(TCB0 + CCMP, 0x40);
        mcu.put_word(TCB0 + CNT, count);
        mcu.set(&[(TCB0 + INTCTRL, enabled), (TCB0 + CTRLA, ENABLE)]);
        // CAPT is set after 65 cycles, or OVF after 16.
        mcu.run_for(if count == 0 { 0x60 } else { 0x30 });
        assert_eq!(mcu.r(20), expected, "{enabled} {count:#x}");
    }
}

/// Section 22.5.1: EVENT counts the positive edges of the event COUNT, and the
/// values between CLKTCA and that are reserved.
#[test]
fn the_counter_counts_the_rising_edges_of_an_event() {
    let mut mcu = bench(PERIODIC, 2, 0);
    mcu.set(&[(TCB0_CAPT, 0), (TCB0_COUNT, 1)]);
    let start = start(&mut mcu, EVENT);
    events(&mut mcu, start, &[10, 15, 20, 25, 30, 35]);
    let mut counts = Vec::new();
    for cycle in [12, 13, 22, 23, 32, 33] {
        mcu.run_to(start + cycle);
        counts.push(mcu.get_word(TCB0 + CNT));
    }
    assert_eq!(counts, [0, 1, 1, 2, 2, 0]);
    assert_eq!(mcu.get(TCB0 + INTFLAGS), CAPT);
}

#[test]
fn a_reserved_clock_faults() {
    for clksel in 3..=6 {
        let fault = Bench::two(SLEEPER).put(TCB0 + CTRLA, clksel << 1).unwrap_err();
        assert_fault(&fault, "TCB0", "a reserved clock");
    }
}

/// Section 22.3.4: CAPT takes the synchronous part of a channel, so that the
/// delay is that of section 15.3.2.5 alone. An event of software needs none:
/// its capture has the count of its own cycle. Section 22.5.1: with CASCADE the
/// event is "delayed by one peripheral clock cycle". With EDGE it is the end
/// of the event that captures, a cycle later too. Microchip's simulator gives
/// this program the same.
#[test]
fn a_capture_has_the_count_of_its_event() {
    let program = avr_asm!(
        mcu = "attiny1627",
        "
            ldi r16, 1
            sts 0x1b0, r16      ; EVSYS.USERTCB0CAPT: channel 0
            ldi r16, 2
            sts 0xa81, r16      ; TCB0.CTRLB: CAPT
            sts 0xa84, r18      ; TCB0.EVCTRL
            ldi r16, 1
            sts 0xa80, r19      ; TCB0.CTRLA
            nop
            sts 0x180, r16      ; EVSYS.SWEVENTA
            nop
            nop
            nop
            nop
            lds r20, 0xa8c      ; TCB0.CCMPL
            rjmp .-2
        "
    );
    for (ctrla, evctrl, count) in [(0, 0, 3), (0, EDGE, 4), (CASCADE, 0, 4), (CASCADE, EDGE, 5)] {
        let mut mcu = Bench::two(program);
        mcu.cpu.cpu.r[18] = evctrl | CAPTEI;
        mcu.cpu.cpu.r[19] = ctrla | ENABLE;
        mcu.run_for(100);
        assert_eq!(mcu.r(20), count, "{ctrla:#x} {evctrl:#x}");
    }
}

/// Section 22.3.3.3: TCB0 counts cycles, and TCB1 its overflows. With CASCADE
/// for TCB1 alone an event has both captured the two halves of one number, also
/// at the carry.
#[test]
fn two_timers_capture_a_number_of_32_bits() {
    for cycles in 0..32 {
        let mut mcu = Bench::two(SLEEPER);
        mcu.run_for(10);
        // OVF of TCB0 on channel 0, and software on channel 1.
        mcu.set(&[(CHANNEL0, 0xA1), (TCB1_COUNT, 1), (TCB0_CAPT, 2), (TCB1_CAPT, 2)]);
        for timer in [TCB0, TCB1] {
            mcu.set(&[(timer + CTRLB, CAPTURE), (timer + EVCTRL, CAPTEI)]);
        }
        mcu.put_word(TCB0 + CNT, 0xFFF0);
        mcu.put_word(TCB1 + CNT, 0x1233);
        mcu.put(TCB1 + CTRLA, CASCADE | EVENT | ENABLE).unwrap();
        let start = start(&mut mcu, 0);
        mcu.run_to(start + cycles);
        mcu.put(SWEVENTA, 1 << 1).unwrap();
        mcu.run_for(10);
        let high = u32::from(mcu.get_word(TCB1 + CCMP)) << 16;
        let captured = high | u32::from(mcu.get_word(TCB0 + CCMP));
        assert_eq!(captured, 0x1233_FFF0 + cycles as u32, "{cycles}");
    }
}

/// Section 22.3.3.1.2: the counter stops with the second edge. It then has the
/// cycles between them, as in Microchip's simulator, where that of the 1-series
/// has one less.
#[test]
fn timeout_mode_counts_the_cycles_between_two_edges() {
    for (evctrl, edges, length) in [(0, &[20, 30][..], 10), (EDGE, &[5, 20, 46], 26)] {
        let mut mcu = bench(TIMEOUT, 100, CAPTEI | evctrl);
        let start = start(&mut mcu, 0);
        events(&mut mcu, start, edges);
        mcu.run_to(start + 28);
        assert_eq!(mcu.get(TCB0 + STATUS), 1);
        mcu.run_to(start + 60);
        assert_eq!((mcu.get_word(TCB0 + CNT), mcu.get(TCB0 + STATUS)), (length, 0), "{evctrl}");
    }
}

/// Section 22.5.3: with EDGE either edge starts the counter in single-shot
/// mode, and without it the positive one alone.
#[test]
fn either_edge_starts_a_single_shot_with_edge() {
    for (evctrl, expected) in [(0, &[13, 19][..]), (EDGE, &[13, 19, 43, 49])] {
        let mut mcu = bench(SINGLE | CCMPEN, 5, CAPTEI | evctrl);
        // At TOP it does not start by itself: section 22.3.3.1.7.
        mcu.put_word(TCB0 + CNT, 5);
        let start = start(&mut mcu, 0);
        events(&mut mcu, start, &[10, 40]);
        mcu.run_to(start + 80);
        assert_eq!(mcu.edges_after(WO, start), expected, "{evctrl}");
    }
}

/// Section 22.3.3.1.7: with ASYNC the output goes high as the event arrives,
/// and "the counter will still start counting two clock cycles after the event
/// is received". Section 22.3.4: the event may be shorter than a cycle.
#[test]
fn a_single_shot_can_start_without_a_clock() {
    let mut mcu = bench(SINGLE | CCMPEN | ASYNC, 5, CAPTEI);
    mcu.put_word(TCB0 + CNT, 5);
    let start = start(&mut mcu, 0);
    let time = mcu.time_of_cycle(start + 10) + Time::from_ns(70);
    mcu.pin_from("PA1", High, time);
    mcu.pin_from("PA1", Low, time + Time::from_ns(50));
    mcu.run_to(start + 11);
    assert_eq!((mcu.level(WO), mcu.changed(WO)), (Level::High, time));
    mcu.run_to(start + 13);
    assert_eq!(mcu.get_word(TCB0 + CNT), 0);
    mcu.run_to(start + 40);
    assert_eq!(mcu.changed(WO), mcu.time_of_cycle(start + 19));
}

/// DS80000902F has neither the erratum of events shorter than the clock that
/// CLKSEL selects nor that of FRQPW with a prescaled clock.
#[test]
fn a_slow_clock_measures_short_events() {
    let mut mcu = bench(FRQ, 0, CAPTEI);
    mcu.put(TCA_CTRLA, 3 << 1 | 1).unwrap();
    let from = start(&mut mcu, CLKTCA);
    events(&mut mcu, from, &[40, 42, 200, 202]);
    mcu.run_to(from + 100);
    mcu.get_word(TCB0 + CCMP);
    mcu.run_to(from + 220);
    assert_eq!(mcu.get_word(TCB0 + CCMP), 160 / 8);

    let mut mcu = bench(FRQPW, 0, CAPTEI);
    let from = start(&mut mcu, CLKDIV2);
    events(&mut mcu, from, &[20, 60, 120]);
    mcu.run_to(from + 140);
    assert_eq!((mcu.get_word(TCB0 + CNT), mcu.get_word(TCB0 + CCMP)), (50, 20));
}

/// Section 22.5.1: with SYNCUPD the counter starts again "whenever TCAn is
/// restarted or overflows". An erratum of the 1-series has it ignore the
/// first.
#[test]
fn a_restart_of_tca0_restarts_a_synchronised_counter() {
    let mut mcu = bench(PERIODIC, 0xFFFF, 0);
    mcu.put(TCA_CTRLA, 1).unwrap();
    let start = start(&mut mcu, SYNCUPD);
    mcu.run_to(start + 50);
    assert_eq!(mcu.get_word(TCB0 + CNT), 50);
    // RESTART.
    mcu.put(TCA_CTRLESET, 2 << 2).unwrap();
    mcu.run_to(start + 60);
    assert!((8..=10).contains(&mcu.get_word(TCB0 + CNT)));
}

/// Sections 21.3.6 and 22.3.6: with RUNSTDBY both timers run in standby mode,
/// and the TCB can count the clock of TCA0 there.
#[test]
fn the_clock_of_tca0_goes_on_in_standby_mode() {
    let program = avr_asm!(mcu = "attiny1627", "ldi r16, 3\n sts 0x50, r16\n sleep\n rjmp .-2");
    let mut mcu = Bench::two(program);
    mcu.put_word(TCB0 + CCMP, 0xFFFF);
    mcu.set(&[(TCA_CTRLA, 1 << 7 | 3 << 1 | 1), (TCB0 + CTRLA, RUNSTDBY | CLKTCA | ENABLE)]);
    mcu.run_for(400);
    assert!(mcu.sleeps());
    let before = mcu.get_word(TCB0 + CNT);
    mcu.run_for(800);
    assert_eq!(mcu.get_word(TCB0 + CNT) - before, 100);
}

/// DS80000902F section 2.7.1: CNT and CCMP are registers of 16 bits in 8-bit
/// PWM mode too, so that the low byte waits for the high one.
#[test]
fn the_registers_have_16_bits_in_pwm_mode() {
    let mut mcu = bench(PWM8, 0x0409, 0);
    mcu.put(TCB0 + CCMP, 0x33).unwrap();
    assert_eq!(mcu.get_word(TCB0 + CCMP), 0x0409);
    mcu.put_word(TCB0 + CCMP, 0x1133);
    assert_eq!(mcu.get_word(TCB0 + CCMP), 0x1133);
}
