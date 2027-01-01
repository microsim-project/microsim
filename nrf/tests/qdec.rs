//! The QDEC. 4413_417 v1.11 section 6.18.

use microsim_core::sim::net::{Drive, DriverId, Level};
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, bench, idle, level, skip, until};

const QDEC: u32 = 0x4001_2000;
const START: u32 = QDEC;
const STOP: u32 = QDEC + 0x004;
const READCLRACC: u32 = QDEC + 0x008;
const RDCLRACC: u32 = QDEC + 0x00C;
const RDCLRDBL: u32 = QDEC + 0x010;
const SAMPLERDY: u32 = QDEC + 0x100;
const REPORTRDY: u32 = QDEC + 0x104;
const ACCOF: u32 = QDEC + 0x108;
const DBLRDY: u32 = QDEC + 0x10C;
const STOPPED: u32 = QDEC + 0x110;
const SHORTS: u32 = QDEC + 0x200;
const INTENSET: u32 = QDEC + 0x304;
const ENABLE: u32 = QDEC + 0x500;
const LEDPOL: u32 = QDEC + 0x504;
const SAMPLEPER: u32 = QDEC + 0x508;
const SAMPLE: u32 = QDEC + 0x50C;
const REPORTPER: u32 = QDEC + 0x510;
const ACC: u32 = QDEC + 0x514;
const ACCREAD: u32 = QDEC + 0x518;
const PSEL_LED: u32 = QDEC + 0x51C;
const PSEL_A: u32 = QDEC + 0x520;
const PSEL_B: u32 = QDEC + 0x524;
const DBFEN: u32 = QDEC + 0x528;
const LEDPRE: u32 = QDEC + 0x540;
const ACCDBL: u32 = QDEC + 0x544;
const ACCDBLREAD: u32 = QDEC + 0x548;

/// PIN_CNF of the pins of the phases, P0.11 and P0.12, and of the LED, P0.13.
const PIN_CNF: u32 = 0x5000_0700 + 4 * 11;
const LED: &str = "P0.13";

/// The cycles of a microsecond, and of the shortest sample period.
const US: u64 = 64;
/// Those from STOP to STOPPED.
const STOPPING: u64 = 26;
const PERIOD: u64 = 128 * US;

/// A chip with an encoder on its pins, whose QDEC runs.
struct Encoder {
    mcu: Standalone,
    phases: [DriverId; 2],
    /// Where the encoder is in the four steps of the positive direction.
    place: usize,
    /// The cycle a sample period before the first sample.
    start: u64,
}

impl Encoder {
    fn new(registers: &[(u32, u32)]) -> Encoder {
        let mut mcu = idle();
        let phases = ["P0.11", "P0.12"].map(|pad| bench(&mut mcu, pad));
        phases.iter().for_each(|&phase| mcu.sim.drive(phase, Drive::Low));
        for n in 0..3 {
            mcu.set(PIN_CNF + 4 * n, 0);
        }
        for (register, value) in [(PSEL_A, 11), (PSEL_B, 12)] {
            mcu.set(register, value);
        }
        for &(register, value) in registers {
            mcu.set(register, value);
        }
        mcu.set(ENABLE, 1);
        let value = |register| registers.iter().find(|one| one.0 == register).map(|one| one.1);
        let ledpre = if value(DBFEN) == Some(1) { 0 } else { value(LEDPRE).unwrap_or(16) + 1 };
        let start = mcu.cycles() + u64::from(ledpre) * US;
        mcu.set(START, 1);
        Encoder { mcu, phases, place: 0, start }
    }

    /// Turn the encoder by `steps`: 00, 01, 11 and 10 is the positive direction
    /// (table 32).
    fn turn(&mut self, steps: i32) {
        self.place = (self.place as i32 + steps).rem_euclid(4) as usize;
        let levels = [[false, false], [false, true], [true, true], [true, false]][self.place];
        for (driver, high) in self.phases.into_iter().zip(levels) {
            self.mcu.sim.drive(driver, if high { Drive::High } else { Drive::Low });
        }
    }

    /// Run until just after the sample with the number `n`, from 1 on.
    fn sample(&mut self, n: u64) {
        until(&mut self.mcu, self.start + n * PERIOD + 1);
    }

    fn get<const N: usize>(&mut self, registers: [u32; N]) -> [i32; N] {
        registers.map(|register| self.mcu.get(register) as i32)
    }
}

/// Section 6.18.7.16: a sample each 128 µs, and twice that for each greater
/// value of SAMPLEPER. The first comes 145.6 µs after the first START on an
/// nRF52840-QIAA-D, which is a period, the 16 µs of LEDPRE and up to two more.
#[test]
fn a_sample_comes_each_sample_period() {
    for sampleper in [0, 1, 3] {
        let mut encoder = Encoder::new(&[(SAMPLEPER, sampleper), (INTENSET, 1)]);
        for n in 1..4 {
            let due = encoder.start + n * (PERIOD << sampleper);
            until(&mut encoder.mcu, due - 1);
            assert_eq!(encoder.get([SAMPLERDY]), [0]);
            until(&mut encoder.mcu, due + 1);
            assert_eq!(encoder.get([SAMPLERDY]), [1]);
            assert!(encoder.mcu.requested(18));
            encoder.mcu.set(SAMPLERDY, 0);
        }
    }
}

/// Table 32: SAMPLE, and what ACC and ACCDBL accumulate.
#[test]
fn the_accumulators_have_the_movement_and_the_double_transitions() {
    let mut encoder = Encoder::new(&[]);
    encoder.sample(1);
    assert_eq!(encoder.get([SAMPLE, ACC, ACCDBL]), [0, 0, 0]);
    let turns = [(1, 1, 1, 0), (1, 1, 2, 0), (0, 0, 2, 0), (2, 2, 2, 1), (-1, -1, 1, 1)];
    let more = [(-1, -1, 0, 1), (-1, -1, -1, 1), (2, 2, -1, 2)];
    for (n, (steps, sample, acc, accdbl)) in (2..).zip(turns.into_iter().chain(more)) {
        encoder.turn(steps);
        encoder.sample(n);
        assert_eq!(encoder.get([SAMPLE, ACC, ACCDBL]), [sample, acc, accdbl], "{n}");
    }
}

/// Sections 6.18.7.20 and 6.18.7.27: each task copies the accumulators that it
/// clears.
#[test]
fn the_tasks_read_and_clear_the_accumulators() {
    let all = [ACC, ACCREAD, ACCDBL, ACCDBLREAD];
    for (task, expected) in
        [(READCLRACC, [0, 1, 0, 1]), (RDCLRACC, [0, 1, 1, 0]), (RDCLRDBL, [1, 0, 0, 1])]
    {
        let mut encoder = Encoder::new(&[]);
        for (n, steps) in [(1, 0), (2, 1), (3, 2)] {
            encoder.turn(steps);
            encoder.sample(n);
        }
        assert_eq!(encoder.get(all), [1, 0, 1, 0]);
        encoder.mcu.set(task, 1);
        assert_eq!(encoder.get(all), expected);
    }
}

/// Sections 6.18.7.7, 6.18.7.9 and 6.18.7.18: a report comes after REPORTPER
/// samples if there was movement, or a double transition.
#[test]
fn a_report_comes_after_its_samples_if_there_is_something_to_report() {
    for (steps, events) in [(0, [0, 0]), (1, [1, 0]), (2, [0, 1])] {
        let mut encoder = Encoder::new(&[]);
        encoder.sample(1);
        encoder.turn(steps);
        encoder.sample(9);
        assert_eq!(encoder.get([REPORTRDY, DBLRDY]), [0, 0]);
        encoder.sample(10);
        assert_eq!(encoder.get([REPORTRDY, DBLRDY]), events);
    }
    // 1 sample/report.
    let mut encoder = Encoder::new(&[(REPORTPER, 8)]);
    encoder.sample(1);
    encoder.turn(1);
    encoder.sample(2);
    assert_eq!(encoder.get([REPORTRDY]), [1]);
}

/// Section 6.18.7.19: ACC goes up to 1023, a sample that would overflow it
/// "will be ignored and an overflow event ( ACCOF ) will be generated".
#[test]
fn a_full_accumulator_ignores_more_movement() {
    for (step, end) in [(1, 1023), (-1, -1024)] {
        let mut encoder = Encoder::new(&[]);
        encoder.sample(1);
        let count = u64::from(i32::unsigned_abs(end));
        for n in 0..count {
            encoder.turn(step);
            encoder.sample(n + 2);
        }
        assert_eq!(encoder.get([ACC, ACCOF]), [end, 0]);
        encoder.turn(step);
        encoder.sample(count + 2);
        assert_eq!(encoder.get([ACC, ACCOF]), [end, 1]);
        encoder.turn(-step);
        encoder.sample(count + 3);
        assert_eq!(encoder.get([ACC]), [end - step]);
    }
}

/// Section 6.18.7.26: ACCDBL stops at 15, and ACCOF comes with each double
/// transition after that.
#[test]
fn double_transitions_after_the_fifteenth_are_an_overflow() {
    let mut encoder = Encoder::new(&[]);
    encoder.sample(1);
    for n in 2..=16 {
        encoder.turn(2);
        encoder.sample(n);
    }
    assert_eq!(encoder.get([ACCDBL, ACCOF]), [15, 0]);
    encoder.turn(2);
    encoder.sample(17);
    assert_eq!(encoder.get([ACCDBL, ACCOF]), [15, 1]);
}

/// Section 6.18.7.11.
#[test]
fn the_shortcuts_clear_and_stop() {
    let registers = [ACC, ACCREAD, ACCDBL, ACCDBLREAD, STOPPED];
    for (short, steps, expected) in [
        (0, 1, [0, 1, 0, 0, 0]),
        (1, 0, [0, 0, 0, 0, 1]),
        (2, 1, [0, 1, 0, 0, 0]),
        (3, 1, [1, 0, 0, 0, 1]),
        (4, 2, [0, 0, 0, 1, 0]),
        (5, 2, [0, 0, 1, 0, 1]),
        (6, 1, [0, 1, 0, 0, 0]),
    ] {
        let mut encoder = Encoder::new(&[(REPORTPER, 8), (SHORTS, 1 << short)]);
        encoder.sample(1);
        if short != 1 {
            encoder.turn(steps);
            encoder.sample(2);
        }
        skip(&mut encoder.mcu, STOPPING);
        assert_eq!(encoder.get(registers), expected, "{short}");
    }
}

/// Section 6.18.2: "The LED is switched on for a set period before sampling and
/// then switched off immediately after", and 6.18.7.15 has its polarity.
#[test]
fn the_led_is_on_before_each_sample() {
    for (ledpol, on, off) in [(0, Level::Low, Level::High), (1, Level::High, Level::Low)] {
        let registers = [(PSEL_LED, 13), (LEDPOL, ledpol), (LEDPRE, 20)];
        let mut encoder = Encoder::new(&registers);
        for n in 1..3 {
            let sampled = encoder.start + n * PERIOD;
            for (cycle, expected) in
                [(sampled - 20 * US - 2, off), (sampled - 20 * US + 1, on), (sampled - 1, on)]
            {
                until(&mut encoder.mcu, cycle);
                assert_eq!(level(&encoder.mcu, LED), expected);
            }
            until(&mut encoder.mcu, sampled + 1);
            assert_eq!(level(&encoder.mcu, LED), off);
        }
    }
}

/// Section 6.18.3: "The LED will always be ON when the debounce filters are
/// enabled".
#[test]
fn the_led_stays_on_with_the_debounce_filters() {
    let mut encoder = Encoder::new(&[(PSEL_LED, 13), (LEDPOL, 1), (DBFEN, 1)]);
    for _ in 0..10 {
        skip(&mut encoder.mcu, PERIOD / 4);
        assert_eq!(level(&encoder.mcu, LED), Level::High);
    }
    encoder.mcu.set(STOP, 1);
    skip(&mut encoder.mcu, 2);
    assert_eq!(level(&encoder.mcu, LED), Level::Low);
}

/// Section 6.18.3: "The filters require all of the samples within this sample
/// period to equal before the input signal is accepted", so that "displacements
/// reported by the QDEC peripheral are delayed by one SAMPLEPER period."
#[test]
fn the_debounce_filters_delay_a_movement_by_a_period() {
    let mut encoder = Encoder::new(&[(DBFEN, 1)]);
    encoder.sample(1);
    skip(&mut encoder.mcu, PERIOD / 2);
    encoder.turn(1);
    encoder.sample(2);
    assert_eq!(encoder.get([SAMPLE, ACC]), [0, 0]);
    encoder.sample(3);
    assert_eq!(encoder.get([SAMPLE, ACC]), [1, 1]);
}

/// Section 6.18.3: "Any signal with a steady state shorter than SAMPLEPER will
/// always be suppressed by the filter."
#[test]
fn the_debounce_filters_suppress_a_bouncing_phase() {
    let bounce = |dbfen| {
        let mut encoder = Encoder::new(&[(DBFEN, dbfen)]);
        encoder.sample(1);
        for n in 2..10 {
            skip(&mut encoder.mcu, PERIOD / 2);
            encoder.turn(if n % 2 == 0 { 1 } else { -1 });
            encoder.sample(n);
        }
        encoder.get([ACCDBL, SAMPLE, ACC])
    };
    assert_eq!(bounce(0), [0, -1, 0]);
    assert_eq!(bounce(1), [0, 0, 0]);
}

/// Section 6.18.3: "the filter inputs are sampled at a fixed 1 MHz frequency",
/// which misses a pulse between two samples.
#[test]
fn the_debounce_filters_miss_a_pulse_between_their_samples() {
    // The pulse starts this many eighths of a microsecond after a sample, and
    // takes half of one.
    for (eighths, samples) in [(2, [1, 0]), (6, [0, 1])] {
        let mut encoder = Encoder::new(&[(DBFEN, 1)]);
        encoder.sample(1);
        encoder.turn(1);
        let after = encoder.start + PERIOD + 50 * US + eighths * US / 8;
        until(&mut encoder.mcu, after);
        encoder.turn(-1);
        until(&mut encoder.mcu, after + US / 2);
        encoder.turn(1);
        let got = [2, 3].map(|n| {
            encoder.sample(n);
            encoder.get([SAMPLE])[0]
        });
        assert_eq!(got, samples, "{eighths}");
    }
}

/// STOPPED comes 0.4 µs after a STOP on an nRF52840-QIAA-D, also if the QDEC
/// does not run. There are no samples after it. nrfx's driver disables the QDEC
/// right after the STOP.
#[test]
fn a_stop_ends_the_samples() {
    let mut encoder = Encoder::new(&[(PSEL_LED, 13)]);
    encoder.sample(1);
    encoder.mcu.set(SAMPLERDY, 0);
    encoder.mcu.set(STOP, 1);
    encoder.mcu.set(ENABLE, 0);
    skip(&mut encoder.mcu, STOPPING - 1);
    assert_eq!(encoder.get([STOPPED]), [0]);
    skip(&mut encoder.mcu, 2);
    assert_eq!(encoder.get([STOPPED]), [1]);
    skip(&mut encoder.mcu, 3 * PERIOD);
    assert_eq!(encoder.get([SAMPLERDY]), [0]);
    let mut mcu = idle();
    mcu.set(ENABLE, 1);
    mcu.set(STOP, 1);
    skip(&mut mcu, STOPPING + 1);
    assert_eq!(mcu.get(STOPPED), 1);
    // The pins are the GPIO's again.
    encoder.mcu.set(PIN_CNF + 8, 1);
    skip(&mut encoder.mcu, 2);
    assert_eq!(level(&encoder.mcu, LED), Level::Low);
}

/// The document does not say what the first sample after a START is compared
/// with. On an nRF52840-QIAA-D that is the last one before it, also if the QDEC
/// was disabled since, and it comes 16.8 µs after the START if ENABLE stayed.
#[test]
fn the_first_sample_is_compared_with_the_last_one_before_the_start() {
    for is_disabled in [false, true] {
        let mut encoder = Encoder::new(&[]);
        encoder.turn(1);
        encoder.sample(1);
        assert_eq!(encoder.get([SAMPLE, ACC]), [1, 1]);
        encoder.mcu.set(STOP, 1);
        skip(&mut encoder.mcu, STOPPING + 1);
        if is_disabled {
            encoder.mcu.set(ENABLE, 0);
            encoder.mcu.set(ENABLE, 1);
        }
        encoder.turn(-1);
        encoder.mcu.set(SAMPLERDY, 0);
        encoder.mcu.set(START, 1);
        let first = if is_disabled { PERIOD } else { 0 } + 17 * US;
        skip(&mut encoder.mcu, first - 1);
        assert_eq!(encoder.get([SAMPLERDY]), [0]);
        skip(&mut encoder.mcu, 2);
        assert_eq!(encoder.get([SAMPLERDY, SAMPLE, ACC]), [1, -1, 0]);
        skip(&mut encoder.mcu, PERIOD);
        assert_eq!(encoder.get([SAMPLE]), [0]);
    }
}

/// A phase that nobody drives is a finding with the first sample.
#[test]
fn a_floating_phase_is_a_finding() {
    let mut encoder = Encoder::new(&[]);
    encoder.mcu.sim.drive(encoder.phases[0], Drive::HighZ);
    let end = encoder.mcu.time_of_cycle(encoder.start + PERIOD + 1);
    let fault = encoder.mcu.advance_to(end).unwrap_err().to_string();
    assert!(fault.contains("a phase of the QDEC"), "{fault}");
}

/// What the document does not define or allow.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    for (register, value) in [
        (START, 1),
        (READCLRACC, 1),
        (ENABLE, 2),
        (SAMPLEPER, 11),
        (REPORTPER, 9),
        (LEDPOL, 2),
        (DBFEN, 2),
        (LEDPRE, 0),
        (LEDPRE, 512),
        (SAMPLE, 0),
        (ACC, 0),
    ] {
        assert!(idle().try_set(register, value).is_err(), "{register:#x}");
    }
    for (register, value) in [(START, 1), (SAMPLEPER, 1), (PSEL_A, 14), (ENABLE, 0)] {
        let mut encoder = Encoder::new(&[]);
        assert!(encoder.mcu.try_set(register, value).is_err(), "{register:#x}");
    }
    let mut encoder = Encoder::new(&[]);
    encoder.mcu.set(STOP, 1);
    assert!(encoder.mcu.try_set(START, 1).is_err(), "before STOPPED");
    let mut mcu = idle();
    mcu.set(PSEL_A, 11);
    mcu.set(ENABLE, 1);
    assert!(mcu.try_set(START, 1).is_err(), "the input buffer is disconnected");
    let mut mcu = idle();
    for (register, value) in [(PIN_CNF + 8, 0), (PSEL_LED, 13), (LEDPRE, 128), (ENABLE, 1)] {
        mcu.set(register, value);
    }
    assert!(mcu.try_set(START, 1).is_err(), "the LED would never be off");
}
