//! The PWMs. 4413_417 v1.11 section 6.17.

use microsim_core::FindingKind;
use microsim_core::sim::net::Level;
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, idle, level, program, skip, trace, until};

const PWM0: u32 = 0x4001_C000;
const STOP: u32 = 0x004;
const SEQSTART: [u32; 2] = [0x008, 0x00C];
const NEXTSTEP: u32 = 0x010;
const STOPPED: u32 = 0x104;
const SEQSTARTED: [u32; 2] = [0x108, 0x10C];
const SEQEND: [u32; 2] = [0x110, 0x114];
const PWMPERIODEND: u32 = 0x118;
const LOOPSDONE: u32 = 0x11C;
const SHORTS: u32 = 0x200;
const INTENSET: u32 = 0x304;
const ENABLE: u32 = 0x500;
const MODE: u32 = 0x504;
const COUNTERTOP: u32 = 0x508;
const PRESCALER: u32 = 0x50C;
const DECODER: u32 = 0x510;
const LOOP: u32 = 0x514;
const PSEL: u32 = 0x560;

const fn ptr(sequence: u32) -> u32 {
    0x520 + 0x20 * sequence
}

const fn cnt(sequence: u32) -> u32 {
    ptr(sequence) + 4
}

const fn refresh(sequence: u32) -> u32 {
    ptr(sequence) + 8
}

const fn end_delay(sequence: u32) -> u32 {
    ptr(sequence) + 12
}

/// LOAD and MODE of DECODER.
const GROUPED: u32 = 1;
const INDIVIDUAL: u32 = 2;
const WAVE_FORM: u32 = 3;
const NEXT_STEP: u32 = 1 << 8;

const UP_AND_DOWN: u32 = 1;

/// The polarity of a value: the first edge falls, so that the pulse is as long
/// as the value.
const FALLING: u16 = 1 << 15;

const OUTS: [&str; 4] = ["P0.13", "P0.14", "P0.15", "P0.16"];
/// The cycles from SEQSTART to the first period.
const STARTING: u64 = 32;
/// Where the sequences are.
const VALUES: [u32; 2] = [0x2000_0100, 0x2000_0200];

/// A PWM at `base` with all its pins, a COUNTERTOP of 10 and the sequences
/// `values`, which are played without a REFRESH.
fn chip_at(base: u32, values: [&[u16]; 2]) -> Standalone {
    let mut mcu = idle();
    for (n, values) in (0..).zip(values) {
        for (word, values) in (0..).zip(values.chunks(2)) {
            let high = values.get(1).copied().unwrap_or(0);
            let value = u32::from(values[0]) | u32::from(high) << 16;
            program(&mut mcu, VALUES[n as usize] + 4 * word, value);
        }
        mcu.set(base + ptr(n), VALUES[n as usize]);
        mcu.set(base + cnt(n), values.len() as u32);
        mcu.set(base + refresh(n), 0);
    }
    for n in 0..4 {
        mcu.set(base + PSEL + 4 * n, 13 + n);
        // Outputs, which the GPIO drives low.
        mcu.set(0x5000_0700 + 4 * (13 + n), 1);
    }
    mcu.set(base + COUNTERTOP, 10);
    mcu.set(base + ENABLE, 1);
    mcu
}

fn chip(values: [&[u16]; 2]) -> Standalone {
    chip_at(PWM0, values)
}

/// The levels of the first `outputs` in each of the next `ticks` of 16 MHz.
fn ticks<const N: usize>(mcu: &mut Standalone, ticks: u64) -> [String; N] {
    let pads = std::array::from_fn(|n| OUTS[n]);
    trace(mcu, pads, 4 * ticks).map(|levels| levels.chars().step_by(4).collect())
}

/// The high ticks of the first output in each of the next `periods` of 10
/// ticks.
fn highs(mcu: &mut Standalone, periods: u64) -> Vec<usize> {
    let [levels] = ticks(mcu, 10 * periods);
    let levels: Vec<_> = levels.chars().collect();
    levels.chunks(10).map(|period| period.iter().filter(|&&level| level == '1').count()).collect()
}

fn get(mcu: &mut Standalone, register: u32) -> u32 {
    mcu.get(PWM0 + register)
}

fn set(mcu: &mut Standalone, register: u32, value: u32) {
    mcu.set(PWM0 + register, value);
}

/// Start `sequence`, and run until the first period begins.
fn play(mcu: &mut Standalone, sequence: usize) {
    set(mcu, SEQSTART[sequence], 1);
    skip(mcu, STARTING);
}

/// The periods of 10 ticks in which each of `events` comes, of the next
/// `periods`.
fn event_periods<const N: usize>(
    mcu: &mut Standalone,
    events: [u32; N],
    periods: u64,
) -> [Vec<u64>; N] {
    let mut seen = [(); N].map(|()| Vec::new());
    let start = mcu.cycles();
    for period in 0..periods {
        until(mcu, start + 40 * period + 2);
        for (event, seen) in events.into_iter().zip(&mut seen) {
            if get(mcu, event) != 0 {
                seen.push(period);
                set(mcu, event, 0);
            }
        }
    }
    until(mcu, start + 40 * periods);
    seen
}

/// Section 6.17.1: the polarity 1 "starts high to become low during the given
/// PWM cycle, whereas the inverse occurs when configured for RisingEdge". With
/// it OUT "is held low if the compare value is 0 and held high if set to
/// COUNTERTOP", also by a larger one. "PWM period: TPWM(Up)= TPWM_CLK *
/// COUNTERTOP".
#[test]
fn the_compare_value_sets_the_pulse_in_up_mode() {
    let values = [FALLING | 3, 3, FALLING, 0];
    let mut mcu = chip([&values, &[]]);
    set(&mut mcu, DECODER, INDIVIDUAL);
    play(&mut mcu, 0);
    let period = ["1110000000", "0001111111", "0000000000", "1111111111"];
    assert_eq!(ticks(&mut mcu, 20), period.map(|levels| levels.repeat(2)));

    let mut mcu = chip([&[FALLING | 10, 10, FALLING | 11, 11], &[]]);
    set(&mut mcu, DECODER, INDIVIDUAL);
    play(&mut mcu, 0);
    let period = ["1111111111", "0000000000", "1111111111", "0000000000"];
    assert_eq!(ticks(&mut mcu, 20), period.map(|levels| levels.repeat(2)));
}

/// Section 6.17.1: the counter "will invert the OUT[n] when compare value is
/// hit for the second time. This results in a set of pulses that are
/// center-aligned", and the period is twice as long.
#[test]
fn pulses_are_centred_in_up_and_down_mode() {
    let mut mcu = chip([&[FALLING | 3, 3, FALLING, 10], &[]]);
    set(&mut mcu, DECODER, INDIVIDUAL);
    set(&mut mcu, MODE, UP_AND_DOWN);
    play(&mut mcu, 0);
    let period = [
        "11100000000000000111",
        "00011111111111111000",
        "00000000000000000000",
        "00000000000000000000",
    ];
    assert_eq!(ticks(&mut mcu, 40), period.map(|levels| levels.repeat(2)));
}

/// Section 6.17.5.19: PRESCALER divides the 16 MHz of PWM_CLK by up to 128.
#[test]
fn the_prescaler_divides_the_clock() {
    for prescaler in 0..8 {
        let mut mcu = chip([&[FALLING | 3], &[]]);
        set(&mut mcu, PRESCALER, prescaler);
        play(&mut mcu, 0);
        let tick = 4 << prescaler;
        let start = mcu.cycles();
        for (cycle, expected) in [
            (1, Level::High),
            (3 * tick - 1, Level::High),
            (3 * tick, Level::Low),
            (10 * tick - 1, Level::Low),
            (10 * tick, Level::High),
        ] {
            until(&mut mcu, start + cycle);
            assert_eq!(level(&mcu, OUTS[0]), expected, "{prescaler} {cycle}");
        }
    }
}

/// Figure 83: a value for all outputs, for two of them, or for each, or three
/// and COUNTERTOP.
#[test]
fn load_spreads_the_values() {
    let values = [FALLING | 1, FALLING | 2, FALLING | 3, FALLING | 4];
    let high = |n: usize| format!("{:0<10}", "1".repeat(n));
    for (load, count, highs) in
        [(0, 1, [1, 1, 1, 1]), (GROUPED, 2, [1, 1, 2, 2]), (INDIVIDUAL, 4, [1, 2, 3, 4])]
    {
        let mut mcu = chip([&values[..count], &[]]);
        set(&mut mcu, DECODER, load);
        play(&mut mcu, 0);
        assert_eq!(ticks(&mut mcu, 10), highs.map(high));
    }
    let mut mcu = chip([&[FALLING | 1, FALLING | 2, FALLING | 3, 5, 1, 2, 3, 4], &[]]);
    set(&mut mcu, ENABLE, 0);
    set(&mut mcu, PSEL + 12, u32::MAX);
    set(&mut mcu, ENABLE, 1);
    set(&mut mcu, DECODER, WAVE_FORM);
    play(&mut mcu, 0);
    // A period of 5 and one of 4.
    assert_eq!(ticks(&mut mcu, 9), ["100000111", "110000011", "111000001"]);
}

/// Figure 84: SEQSTARTED comes with the first value of a sequence and SEQEND
/// with the last one, with which the PWM "will then continue". PWMPERIODEND is
/// "emitted at the end of each PWM period".
#[test]
fn a_sequence_is_played_once() {
    let mut mcu = chip([&[1, 2, 3, 4].map(|value| FALLING | value), &[]]);
    play(&mut mcu, 0);
    let events = [SEQSTARTED[0], SEQEND[0], PWMPERIODEND, SEQSTARTED[1], LOOPSDONE];
    let mut playing = chip([&[1, 2, 3, 4].map(|value| FALLING | value), &[]]);
    play(&mut playing, 0);
    assert_eq!(highs(&mut mcu, 6), [1, 2, 3, 4, 4, 4]);
    let periods = event_periods(&mut playing, events, 6);
    assert_eq!(periods, [vec![0], vec![3], vec![1, 2, 3, 4, 5], vec![], vec![]]);
}

/// Section 6.17.2: REFRESH "will instruct a new RAM stored pulse width value on
/// every (N+1)th PWM period". Its reset value is 1.
#[test]
fn a_value_can_stay_for_several_periods() {
    let mut mcu = chip([&[1, 2, 3].map(|value| FALLING | value), &[]]);
    set(&mut mcu, refresh(0), 2);
    play(&mut mcu, 0);
    assert_eq!(highs(&mut mcu, 9), [1, 1, 1, 2, 2, 2, 3, 3, 3]);
    assert_eq!(idle().get(PWM0 + refresh(1)), 1);
}

/// Figures 85 and 87: sequence 1 follows sequence 0 after its ENDDELAY,
/// LOOP.CNT times, and "REFRESH and SEQ[n].ENDDELAY are ignored at the end".
/// LOOPSDONE comes with the last SEQEND[1], as the text has it.
#[test]
fn two_sequences_are_played_in_a_loop() {
    let start = || {
        let mut mcu = chip([&[1, 2], &[3, 4, 5]]);
        set(&mut mcu, LOOP, 2);
        set(&mut mcu, refresh(0), 1);
        set(&mut mcu, end_delay(0), 1);
        set(&mut mcu, end_delay(1), 2);
        play(&mut mcu, 0);
        mcu
    };
    let lows = highs(&mut start(), 20).into_iter().map(|high| 10 - high).collect::<Vec<_>>();
    assert_eq!(lows, [1, 1, 2, 2, 2, 3, 4, 5, 5, 5, 1, 1, 2, 2, 2, 3, 4, 5, 5, 5]);
    let events = [SEQSTARTED[0], SEQEND[0], SEQSTARTED[1], SEQEND[1], LOOPSDONE];
    let periods = event_periods(&mut start(), events, 20);
    assert_eq!(periods, [vec![0, 10], vec![2, 12], vec![5, 15], vec![7, 17], vec![17]]);
}

/// Figure 88: a loop that starts with sequence 1 ends with it too, so that
/// sequence 0 is played once less.
#[test]
fn a_loop_can_start_with_sequence_1() {
    let mut mcu = chip([&[1, 2], &[3, 4]]);
    set(&mut mcu, LOOP, 2);
    play(&mut mcu, 1);
    let events = [SEQSTARTED[0], SEQSTARTED[1], LOOPSDONE];
    assert_eq!(event_periods(&mut mcu, events, 10), [vec![2], vec![0, 4], vec![5]]);
}

/// Section 6.17.5.12: LOOPSDONE can start a sequence, and SEQEND and LOOPSDONE
/// can stop the PWM at the end of the period.
#[test]
fn shortcuts_go_on_or_stop() {
    for (n, first) in [(2, 1), (3, 3)] {
        let mut mcu = chip([&[1, 2], &[3, 4]]);
        set(&mut mcu, LOOP, 1);
        set(&mut mcu, SHORTS, 1 << n);
        play(&mut mcu, 0);
        let lows: Vec<_> = highs(&mut mcu, 6).into_iter().map(|high| 10 - high).collect();
        assert_eq!(lows, [1, 2, 3, 4, first, first + 1]);
    }
    for (n, sequence, loops, stopped) in [(0, 0, 0, 2), (1, 1, 0, 2), (4, 0, 1, 4)] {
        let mut mcu = chip([&[1, 2], &[3, 4]]);
        set(&mut mcu, LOOP, loops);
        set(&mut mcu, SHORTS, 1 << n);
        play(&mut mcu, sequence);
        assert_eq!(event_periods(&mut mcu, [STOPPED], 8), [vec![stopped]]);
    }
}

/// Section 6.17.2: "A STOPPED event is generated when the PWM generation has
/// stopped at the end of currently running PWM period, and the pins go into
/// their idle state as defined in GPIO OUT register."
#[test]
fn stop_waits_for_the_end_of_the_period() {
    for (base, irq) in [(PWM0, 28), (0x4002_1000, 33), (0x4002_2000, 34), (0x4002_D000, 45)] {
        let mut mcu = chip_at(base, [&[7], &[]]);
        mcu.set(0x5000_0508, 1 << 14);
        mcu.set(base + INTENSET, 1 << 1);
        mcu.set(base + SEQSTART[0], 1);
        skip(&mut mcu, STARTING);
        let start = mcu.cycles();
        until(&mut mcu, start + 45);
        assert_eq!(level(&mcu, OUTS[1]), Level::Low);
        mcu.set(base + STOP, 1);
        until(&mut mcu, start + 79);
        assert_eq!((level(&mcu, OUTS[0]), mcu.get(base + STOPPED)), (Level::High, 0));
        until(&mut mcu, start + 81);
        assert_eq!([level(&mcu, OUTS[0]), level(&mcu, OUTS[1])], [Level::Low, Level::High]);
        assert_eq!(mcu.get(base + STOPPED), 1);
        assert!(mcu.requested(irq));
        skip(&mut mcu, 200);
        assert_eq!(level(&mcu, OUTS[0]), Level::Low);
        // It can start once more.
        mcu.set(base + SEQSTART[0], 1);
        skip(&mut mcu, STARTING + 30);
        assert_eq!(level(&mcu, OUTS[0]), Level::High);
    }
}

/// A PWM that generates nothing has stopped already.
#[test]
fn an_idle_pwm_stops_at_once() {
    let mut mcu = chip([&[7], &[]]);
    set(&mut mcu, STOP, 1);
    assert_eq!(get(&mut mcu, STOPPED), 1);
}

/// Section 6.17.4: the pins are the GPIO's again while the "PWM module itself
/// is temporarily disabled".
#[test]
fn disabling_the_pwm_gives_the_pins_back() {
    let mut mcu = chip([&[FALLING | 9], &[]]);
    play(&mut mcu, 0);
    skip(&mut mcu, 10);
    assert_eq!(level(&mcu, OUTS[0]), Level::High);
    set(&mut mcu, ENABLE, 0);
    assert_eq!(level(&mcu, OUTS[0]), Level::Low);
    set(&mut mcu, ENABLE, 1);
    play(&mut mcu, 0);
    assert_eq!(highs(&mut mcu, 2), [9, 9]);
}

/// Section 6.17.2: with NextStep "The next value is loaded upon every received
/// NEXTSTEP task", "on the next PWM period", and REFRESH is ignored. Without it
/// the task does nothing.
#[test]
fn next_step_loads_the_next_value() {
    let mut mcu = chip([&[1, 2, 3].map(|value| FALLING | value), &[]]);
    set(&mut mcu, DECODER, NEXT_STEP);
    set(&mut mcu, NEXTSTEP, 1);
    play(&mut mcu, 0);
    assert_eq!(highs(&mut mcu, 3), [1, 1, 1]);
    skip(&mut mcu, 4);
    set(&mut mcu, NEXTSTEP, 1);
    skip(&mut mcu, 36);
    assert_eq!(highs(&mut mcu, 2), [2, 2]);
    skip(&mut mcu, 4);
    set(&mut mcu, NEXTSTEP, 1);
    assert_eq!(get(&mut mcu, SEQEND[0]), 0);
    skip(&mut mcu, 36);
    assert_eq!(highs(&mut mcu, 2), [3, 3]);
    assert_eq!(get(&mut mcu, SEQEND[0]), 1);

    let mut mcu = chip([&[FALLING | 1, FALLING | 2], &[]]);
    set(&mut mcu, refresh(0), 5);
    play(&mut mcu, 0);
    skip(&mut mcu, 4);
    set(&mut mcu, NEXTSTEP, 1);
    skip(&mut mcu, 36);
    assert_eq!(highs(&mut mcu, 2), [1, 1]);
}

/// Table 30: COUNTERTOP is taken "at the end of current PWM period", and
/// SEQ[n].PTR as SEQSTART[n] is sent.
#[test]
fn a_new_countertop_waits_for_the_next_period() {
    let mut mcu = chip([&[FALLING | 3], &[FALLING | 1]]);
    play(&mut mcu, 0);
    skip(&mut mcu, 4);
    set(&mut mcu, COUNTERTOP, 5);
    set(&mut mcu, SEQSTART[1], 1);
    set(&mut mcu, ptr(1), VALUES[0]);
    assert_eq!(ticks(&mut mcu, 14), ["11000000010000"]);
}

/// Section 6.17.1 has COUNTERTOP taken with a value from the RAM. On an
/// nRF52840-QIAA-D one that is written after the last value is not taken, where
/// table 30 has "at the end of current PWM period".
#[test]
fn a_new_countertop_waits_for_a_new_value() {
    let mut mcu = chip([&[3, 3].map(|value| FALLING | value), &[]]);
    set(&mut mcu, refresh(0), 1);
    play(&mut mcu, 0);
    skip(&mut mcu, 4);
    set(&mut mcu, COUNTERTOP, 5);
    skip(&mut mcu, 2 * 40 - 3);
    assert_eq!(ticks(&mut mcu, 10), ["1110011100"]);
    set(&mut mcu, COUNTERTOP, 10);
    assert_eq!(ticks(&mut mcu, 10), ["1110011100"]);
}

/// The document has no time for it. On an nRF52840-QIAA-D the first period
/// begins half a microsecond after SEQSTART. The pins are the GPIO's until
/// then.
#[test]
fn the_first_period_begins_half_a_microsecond_after_seqstart() {
    let mut mcu = chip([&[FALLING | 3], &[]]);
    set(&mut mcu, SEQSTART[0], 1);
    let start = mcu.cycles();
    until(&mut mcu, start + STARTING - 1);
    assert_eq!((level(&mcu, OUTS[0]), get(&mut mcu, SEQSTARTED[0])), (Level::Low, 0));
    until(&mut mcu, start + STARTING + 1);
    assert_eq!((level(&mcu, OUTS[0]), get(&mut mcu, SEQSTARTED[0])), (Level::High, 1));
    // A PWM that is disabled before has not taken them.
    let mut mcu = chip([&[FALLING | 3], &[]]);
    set(&mut mcu, SEQSTART[0], 1);
    set(&mut mcu, ENABLE, 0);
    skip(&mut mcu, 100);
    assert_eq!((level(&mcu, OUTS[0]), get(&mut mcu, SEQSTARTED[0])), (Level::Low, 0));
}

/// The document has one NEXTSTEP for each period. A second one is ignored on an
/// nRF52840-QIAA-D.
#[test]
fn a_second_next_step_in_a_period_is_ignored_with_a_finding() {
    let mut mcu = chip([&[1, 2, 3].map(|value| FALLING | value), &[]]);
    mcu.sim.allow(FindingKind::Undocumented);
    set(&mut mcu, DECODER, NEXT_STEP);
    play(&mut mcu, 0);
    set(&mut mcu, NEXTSTEP, 1);
    assert!(mcu.sim.findings().is_empty());
    set(&mut mcu, NEXTSTEP, 1);
    assert_eq!(mcu.sim.findings()[0].by, "the PWM's second NEXTSTEP in a period");
    assert_eq!(highs(&mut mcu, 4), [1, 2, 2, 2]);
}

/// What the document does not define or allow.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    let refuses = |before: &[(u32, u32)], register, value| {
        let mut mcu = chip([&[1, 2], &[3]]);
        for &(register, value) in before {
            set(&mut mcu, register, value);
        }
        let refused = mcu.try_set(PWM0 + register, value).is_err();
        assert!(refused, "{register:#x} = {value:#x} after {before:x?}");
    };
    refuses(&[(ENABLE, 0)], SEQSTART[0], 1);
    refuses(&[(cnt(0), 0)], SEQSTART[0], 1);
    refuses(&[(ptr(0), 0x1000)], SEQSTART[0], 1);
    refuses(&[(DECODER, INDIVIDUAL)], SEQSTART[0], 1);
    refuses(&[(DECODER, WAVE_FORM), (cnt(0), 4)], SEQSTART[0], 1);
    refuses(&[(SEQSTART[0], 1), (STOP, 1)], SEQSTART[0], 1);
    for (register, value) in [(MODE, 1), (PRESCALER, 1), (DECODER, 1), (LOOP, 1), (PSEL, 1)] {
        refuses(&[(SEQSTART[0], 1)], register, value);
    }
    for (register, value) in [
        (ENABLE, 2),
        (MODE, 2),
        (PRESCALER, 8),
        (DECODER, 4),
        (LOOP, 0x1_0000),
        (COUNTERTOP, 0x8000),
        (cnt(0), 0x8000),
        (refresh(0), 1 << 24),
        (0x530, 0),
    ] {
        refuses(&[], register, value);
    }
    let mut mcu = chip([&[1], &[]]);
    set(&mut mcu, COUNTERTOP, 2);
    let refused = mcu.try_set(PWM0 + SEQSTART[0], 1).is_err();
    let end = mcu.time_of_cycle(mcu.cycles() + STARTING + 4);
    assert!(refused || mcu.advance_to(end).is_err());
}
