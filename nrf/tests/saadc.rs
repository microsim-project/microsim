//! The SAADC. 4413_417 v1.11 section 6.23.

use microsim_core::FindingKind;
use microsim_core::sim::net::Drive;
use microsim_core::units::Voltage;
use microsim_nrf::nrf52840::Standalone;

use crate::chip::{Bus, bench, idle, program, skip, until, word};

const SAADC: u32 = 0x4000_7000;
const START: u32 = SAADC;
const SAMPLE: u32 = SAADC + 0x004;
const STOP: u32 = SAADC + 0x008;
const CALIBRATEOFFSET: u32 = SAADC + 0x00C;
const STARTED: u32 = SAADC + 0x100;
const END: u32 = SAADC + 0x104;
const DONE: u32 = SAADC + 0x108;
const RESULTDONE: u32 = SAADC + 0x10C;
const CALIBRATEDONE: u32 = SAADC + 0x110;
const STOPPED: u32 = SAADC + 0x114;
const INTENSET: u32 = SAADC + 0x304;
const STATUS: u32 = SAADC + 0x400;
const ENABLE: u32 = SAADC + 0x500;
const RESOLUTION: u32 = SAADC + 0x5F0;
const OVERSAMPLE: u32 = SAADC + 0x5F4;
const SAMPLERATE: u32 = SAADC + 0x5F8;
const PTR: u32 = SAADC + 0x62C;
const MAXCNT: u32 = SAADC + 0x630;
const AMOUNT: u32 = SAADC + 0x634;
/// The register of the workarounds that turns the SAADC off and on.
const POWER: u32 = SAADC + 0xFFC;

const fn pselp(channel: u32) -> u32 {
    SAADC + 0x510 + 16 * channel
}

const fn pseln(channel: u32) -> u32 {
    pselp(channel) + 4
}

const fn config(channel: u32) -> u32 {
    pselp(channel) + 8
}

const fn limit(channel: u32) -> u32 {
    pselp(channel) + 12
}

const fn limit_event(channel: u32, is_low: bool) -> u32 {
    SAADC + 0x118 + 8 * channel + 4 * is_low as u32
}

/// PSELP: AIN0 is 1.
const VDD: u32 = 9;
const VDDHDIV5: u32 = 0xD;

/// CONFIG.
const fn gain(gain: u32) -> u32 {
    gain << 8
}
const GAIN1: u32 = gain(5);
const REF_VDD: u32 = 1 << 12;
const fn tacq(tacq: u32) -> u32 {
    tacq << 16
}
const DIFFERENTIAL: u32 = 1 << 20;
const BURST: u32 = 1 << 24;

const BUFFER: u32 = 0x2000_0100;
/// The cycles of a microsecond.
const US: u64 = 64;
/// Those from START to STARTED, and those of a conversion after its
/// acquisition.
const STARTING: u64 = 10 * US;
const CONVERSION: u64 = 92;

/// The pins of AIN0 to AIN7. Section 7.1.
const PADS: [&str; 8] = ["P0.02", "P0.03", "P0.04", "P0.05", "P0.28", "P0.29", "P0.30", "P0.31"];

/// Hold AIN`input` at `volts`.
fn hold(mcu: &mut Standalone, input: usize, volts: f64) {
    let (net, gnd) = (mcu.pad(PADS[input]).unwrap(), mcu.rails.gnd);
    mcu.sim.source_add(net, gnd, Voltage::from_uv((volts * 1e6).round() as i64));
}

/// A chip on 3 V whose SAADC has 12 bits, a buffer for `samples`, and
/// `channels` with their PSELP and CONFIG.
fn chip(channels: &[(u32, u32)], samples: u32) -> Standalone {
    let mut mcu = idle();
    mcu.volts_set(Voltage::from_mv(3000));
    for (n, &(input, value)) in (0..).zip(channels) {
        mcu.set(pselp(n), input);
        mcu.set(config(n), value);
    }
    for (register, value) in [(RESOLUTION, 2), (PTR, BUFFER), (MAXCNT, samples), (ENABLE, 1)] {
        mcu.set(register, value);
    }
    mcu
}

/// START, and run until just after STARTED.
fn start(mcu: &mut Standalone) {
    mcu.set(START, 1);
    skip(mcu, STARTING + 1);
}

/// The result of a conversion of the first channel.
fn convert(mcu: &mut Standalone) -> i16 {
    start(mcu);
    mcu.set(SAMPLE, 1);
    skip(mcu, 50 * US);
    word(mcu, BUFFER) as i16
}

fn sample(mcu: &Standalone, n: u32) -> i16 {
    (word(mcu, BUFFER + 2 * n / 4 * 4) >> (n % 2 * 16)) as i16
}

/// Section 6.23.3: "RESULT = [V(P) – V(N)] * (GAIN/REFERENCE) * 2^(RESOLUTION -
/// m)", and section 6.23.7.26 has the gains and the references.
#[test]
fn a_result_follows_the_formula() {
    let gains = [1.0 / 6.0, 1.0 / 5.0, 1.0 / 4.0, 1.0 / 3.0, 1.0 / 2.0, 1.0, 2.0, 4.0];
    for (n, factor) in (0..).zip(gains) {
        for (reference, bits) in [(0, 0.6), (REF_VDD, 0.75)] {
            let mut mcu = chip(&[(1, gain(n) | reference)], 1);
            hold(&mut mcu, 0, 0.1);
            assert_eq!(convert(&mut mcu), (0.1 * factor / bits * 4096.0_f64).round() as i16);
        }
    }
}

/// RESOLUTION: 8, 10, 12 and 14 bits. The internal reference with a gain of 1/6
/// has a range of 3.6 V (section 6.23.1.4).
#[test]
fn the_resolution_can_be_chosen() {
    for (resolution, result) in [(0, 64), (1, 256), (2, 1024), (3, 4096)] {
        let mut mcu = chip(&[(1, 0)], 1);
        mcu.set(RESOLUTION, resolution);
        hold(&mut mcu, 0, 0.9);
        assert_eq!(convert(&mut mcu), result);
    }
}

/// Section 6.23.7.24 has the inputs, and section 7.1 their pins.
#[test]
fn every_input_can_be_converted() {
    for input in 0..8 {
        let mut mcu = chip(&[(input as u32 + 1, 0)], 1);
        hold(&mut mcu, input, 1.8);
        assert_eq!(convert(&mut mcu), 2048, "AIN{input}");
    }
    assert_eq!(convert(&mut chip(&[(VDD, 0)], 1)), 3413);
    // 0.6 V. "When using VDDHDIV5 as input, the acquisition time must be 10 µs
    // or longer" (section 6.23.1.2).
    assert_eq!(convert(&mut chip(&[(VDDHDIV5, tacq(2))], 1)), 683);
}

/// Section 6.23.3: a differential channel has a bit less, and its results "are
/// sign extended to 16 bits".
#[test]
fn a_differential_channel_takes_the_difference() {
    for (volts, result) in [([0.4, 0.1], 1024), ([0.1, 0.4], -1024), ([2.0, 0.1], 2047)] {
        let mut mcu = chip(&[(1, GAIN1 | DIFFERENTIAL)], 1);
        mcu.set(pseln(0), 2);
        hold(&mut mcu, 0, volts[0]);
        hold(&mut mcu, 1, volts[1]);
        assert_eq!(convert(&mut mcu), result);
    }
}

/// Section 6.23.7.26: TACQ is 3 to 40 µs, and section 6.23.8.1: the conversion
/// takes up to 2 µs more, which were 1.44 µs on an nRF52840-QIAA-D. "A DONE
/// event signals that the sample was taken" and END comes when "MAXCNT [...]
/// values are transferred".
#[test]
fn a_conversion_takes_its_acquisition_and_1_44_us() {
    for (n, us) in (0..).zip([3, 5, 10, 15, 20, 40]) {
        let mut mcu = chip(&[(1, tacq(n))], 1);
        hold(&mut mcu, 0, 1.0);
        mcu.set(INTENSET, 1 << 1);
        start(&mut mcu);
        assert_eq!([STARTED, STATUS].map(|register| mcu.get(register)), [1, 0]);
        let end = mcu.cycles() + us * US + CONVERSION;
        mcu.set(SAMPLE, 1);
        until(&mut mcu, end - 1);
        let events = [STATUS, DONE, RESULTDONE, END, AMOUNT];
        assert_eq!(events.map(|register| mcu.get(register)), [1, 0, 0, 0, 0]);
        until(&mut mcu, end + 1);
        assert_eq!(events.map(|register| mcu.get(register)), [0, 1, 1, 1, 1]);
        assert!(mcu.requested(7));
    }
}

/// Section 6.23.2.3: "one SAMPLE task triggers one conversion per enabled
/// channel", and figure 157: the results follow in the order of the channels,
/// and those of the next SAMPLE after them.
#[test]
fn a_scan_converts_the_channels_in_their_order() {
    let mut mcu = chip(&[(0, 0), (1, 0), (2, 0), (0, 0), (0, 0), (3, 0)], 6);
    for (input, volts) in [(0, 0.9), (1, 1.8), (2, 2.7)] {
        hold(&mut mcu, input, volts);
    }
    start(&mut mcu);
    for (n, end) in [(1, 0), (2, 1)] {
        mcu.set(SAMPLE, 1);
        skip(&mut mcu, 15 * US + 1);
        assert_eq!([mcu.get(AMOUNT), mcu.get(END)], [3 * n, end]);
    }
    let results = [0, 1, 2, 3, 4, 5].map(|n| sample(&mcu, n));
    assert_eq!(results, [1024, 2048, 3072, 1024, 2048, 3072]);
}

/// Section 6.23.2.2: "Triggering the STOP task stops sampling", and SAMPLERATE:
/// "Sample rate is 16 MHz/CC".
#[test]
fn the_internal_timer_samples_continuously() {
    let mut mcu = chip(&[(1, 0)], 100);
    hold(&mut mcu, 0, 1.0);
    // The highest rate, 200 kHz.
    mcu.set(SAMPLERATE, 1 << 12 | 80);
    start(&mut mcu);
    let start = mcu.cycles();
    mcu.set(SAMPLE, 1);
    until(&mut mcu, start + 10 * 5 * US + 1);
    assert_eq!(mcu.get(AMOUNT), 10);
    mcu.set(STOP, 1);
    skip(&mut mcu, 100 * US);
    assert_eq!([mcu.get(STOPPED), mcu.get(AMOUNT), mcu.get(STATUS)], [1, 10, 0]);
}

/// Section 6.23.2.4: "DONE event is generated for every input sample taken.
/// RESULTDONE event is generated for every averaged value".
#[test]
fn oversampling_averages_the_samples_of_several_tasks() {
    let mut mcu = chip(&[(1, 0)], 1);
    let bench = bench(&mut mcu, "P0.02");
    mcu.set(OVERSAMPLE, 2);
    start(&mut mcu);
    for (n, mv) in [900, 900, 1800, 1800].into_iter().enumerate() {
        mcu.sim.drive(bench, Drive::Voltage(Voltage::from_mv(mv)));
        mcu.set(SAMPLE, 1);
        skip(&mut mcu, 6 * US);
        assert_eq!([mcu.get(DONE), mcu.get(RESULTDONE)], [1, u32::from(n == 3)]);
        mcu.set(DONE, 0);
    }
    assert_eq!([mcu.get(END), sample(&mcu, 0) as u32], [1, 1536]);
}

/// BURST of CONFIG: "SAADC takes 2^OVERSAMPLE number of samples as fast as it
/// can, and sends the average to Data RAM."
#[test]
fn a_burst_averages_the_samples_of_one_task() {
    let mut mcu = chip(&[(1, BURST), (2, BURST)], 2);
    hold(&mut mcu, 0, 0.9);
    hold(&mut mcu, 1, 1.8);
    mcu.set(OVERSAMPLE, 3);
    start(&mut mcu);
    let start = mcu.cycles();
    mcu.set(SAMPLE, 1);
    until(&mut mcu, start + 16 * (3 * US + CONVERSION) - 1);
    assert_eq!([mcu.get(END), mcu.get(AMOUNT)], [0, 1]);
    until(&mut mcu, start + 16 * (3 * US + CONVERSION) + 1);
    assert_eq!([mcu.get(END), mcu.get(AMOUNT)], [1, 2]);
    assert_eq!([sample(&mcu, 0), sample(&mcu, 1)], [1024, 2048]);
}

/// Section 6.23.4: RESULT.PTR "is double-buffered, and it can be updated and
/// prepared for the next START task immediately after the STARTED event".
#[test]
fn the_next_buffer_can_be_prepared_after_started() {
    let mut mcu = chip(&[(1, 0)], 1);
    hold(&mut mcu, 0, 0.9);
    start(&mut mcu);
    mcu.set(PTR, BUFFER + 0x10);
    mcu.set(SAMPLE, 1);
    skip(&mut mcu, 6 * US);
    assert_eq!([sample(&mcu, 0), sample(&mcu, 8)], [1024, 0]);
    start(&mut mcu);
    assert_eq!(mcu.get(AMOUNT), 0);
    mcu.set(SAMPLE, 1);
    skip(&mut mcu, 6 * US);
    assert_eq!(sample(&mcu, 8), 1024);
}

/// Section 6.23.7: LIMITH is "Last result is equal or above CH[n].LIMIT.HIGH",
/// and LIMITL "equal or below" LOW.
#[test]
fn the_limits_of_a_channel_have_events() {
    for (low, high, events) in
        [(1000, 1025, [0, 0]), (1000, 1024, [1, 0]), (1024, 2000, [0, 1]), (1023, 2000, [0, 0])]
    {
        let mut mcu = chip(&[(0, 0), (1, 0)], 1);
        hold(&mut mcu, 0, 0.9);
        mcu.set(limit(1), high << 16 | low);
        convert(&mut mcu);
        assert_eq!([false, true].map(|is_low| mcu.get(limit_event(1, is_low))), events);
        assert_eq!([false, true].map(|is_low| mcu.get(limit_event(0, is_low))), [0, 0]);
    }
}

/// Section 6.23.1: "The STOP task also terminates the ongoing sampling", and
/// "If SAADC is not started when the STOP task is triggered, the STOPPED event
/// is still generated." That END comes too is from nrfx,
/// `nrfx_saadc_irq_handler` in `nrfx_saadc.c` of v4.7.1.
#[test]
fn stop_ends_the_buffer() {
    let mut mcu = chip(&[(1, 0)], 2);
    hold(&mut mcu, 0, 0.9);
    mcu.set(STOP, 1);
    assert_eq!([mcu.get(STOPPED), mcu.get(END)], [1, 0]);
    mcu.set(STOPPED, 0);
    convert(&mut mcu);
    mcu.set(SAMPLE, 1);
    mcu.set(STOP, 1);
    assert_eq!([STOPPED, END, STATUS, AMOUNT].map(|register| mcu.get(register)), [1, 1, 0, 1]);
    skip(&mut mcu, 100 * US);
    assert_eq!(sample(&mcu, 1), 0);
    mcu.set(ENABLE, 0);
}

/// Section 6.23.6: "The CALIBRATEDONE event is generated when calibration is
/// finished." How long it takes is not in the document. On an nRF52840-QIAA-D
/// it was 28 µs. Errata 237 and 252
/// (4413_679 v1.4 sections 3.45 and 3.53) forbid it between START and END.
#[test]
fn the_offset_is_calibrated_before_start() {
    let mut mcu = chip(&[(1, 0)], 1);
    mcu.set(CALIBRATEOFFSET, 1);
    skip(&mut mcu, 28 * US - 1);
    assert_eq!(mcu.get(CALIBRATEDONE), 0);
    skip(&mut mcu, 2);
    assert_eq!(mcu.get(CALIBRATEDONE), 1);
    start(&mut mcu);
    assert!(mcu.try_set(CALIBRATEOFFSET, 1).is_err());
}

/// 4413_679 v1.4 section 3.35, erratum 212: a channel converted after a scan
/// needs the workaround, if it has BURST or an acquisition time below 10 µs.
/// "After the workaround is executed, the SAADC configuration is reset."
#[test]
fn one_channel_after_a_scan_needs_the_workaround() {
    for (value, works) in [(0, false), (tacq(1), false), (tacq(2), true), (BURST | tacq(2), false)]
    {
        for has_workaround in [false, true] {
            let mut mcu = chip(&[(VDD, 0), (VDD, 0)], 2);
            convert(&mut mcu);
            if has_workaround {
                let hidden = [0x640, 0x644, 0x648].map(|offset| SAADC + offset);
                let kept = hidden.map(|register| mcu.get(register));
                mcu.set(POWER, 0);
                mcu.get(POWER);
                mcu.set(POWER, 1);
                hidden.into_iter().zip(kept).for_each(|(register, value)| mcu.set(register, value));
                assert_eq!([ENABLE, pselp(0), RESOLUTION].map(|at| mcu.get(at)), [0, 0, 1]);
            }
            for (register, value) in [
                (pselp(0), VDD),
                (pselp(1), 0),
                (config(0), value),
                (PTR, BUFFER),
                (MAXCNT, 1),
                (ENABLE, 1),
            ] {
                mcu.set(register, value);
            }
            start(&mut mcu);
            assert_eq!(mcu.try_set(SAMPLE, 1).is_ok(), works || has_workaround);
        }
    }
}

/// A floating input converts to nothing in particular.
#[test]
fn a_floating_input_is_a_finding() {
    let mut mcu = chip(&[(1, 0)], 1);
    program(&mut mcu, BUFFER, 0);
    start(&mut mcu);
    mcu.set(SAMPLE, 1);
    let end = mcu.time_of_cycle(mcu.cycles() + 400);
    let fault = mcu.advance_to(end).unwrap_err().to_string();
    assert!(fault.contains("the SAADC"), "{fault}");
}

/// The document has no time for it. On an nRF52840-QIAA-D STARTED comes 10 µs
/// after START.
#[test]
fn started_comes_10_us_after_start() {
    let mut mcu = chip(&[(VDD, 0)], 1);
    mcu.set(START, 1);
    skip(&mut mcu, STARTING - 1);
    assert_eq!(mcu.get(STARTED), 0);
    assert!(mcu.try_set(SAMPLE, 1).is_err(), "before STARTED");
    let mut mcu = chip(&[(VDD, 0)], 1);
    start(&mut mcu);
    assert_eq!(mcu.get(STARTED), 1);
}

/// The document does not say what a SAMPLE during a conversion does. An
/// nRF52840-QIAA-D ignores it.
#[test]
fn a_sample_during_a_conversion_is_ignored_with_a_finding() {
    let mut mcu = chip(&[(VDD, tacq(5))], 4);
    mcu.sim.allow(FindingKind::Undocumented);
    start(&mut mcu);
    for _ in 0..3 {
        mcu.set(SAMPLE, 1);
        skip(&mut mcu, 5 * US);
    }
    skip(&mut mcu, 200 * US);
    assert_eq!(mcu.get(AMOUNT), 1);
    assert_eq!(mcu.sim.findings()[0].by, "the SAADC's task SAMPLE during a conversion");
    // So is one by the internal timer: every third comes after the last
    // conversion.
    let mut mcu = chip(&[(VDD, tacq(2))], 100);
    mcu.sim.allow(FindingKind::Undocumented);
    mcu.set(SAMPLERATE, 1 << 12 | 80);
    start(&mut mcu);
    mcu.set(SAMPLE, 1);
    skip(&mut mcu, 150 * US);
    assert_eq!(mcu.get(AMOUNT), 10);
}

/// The document wants a START before a SAMPLE. Without one an nRF52840-QIAA-D
/// gives DONE and RESULTDONE, but no END.
#[test]
fn a_sample_before_any_start_is_lost_with_a_finding() {
    let mut mcu = chip(&[(VDD, 0)], 1);
    mcu.sim.allow(FindingKind::Undocumented);
    program(&mut mcu, BUFFER, 0x1234);
    mcu.set(SAMPLE, 1);
    skip(&mut mcu, 50 * US);
    assert_eq!([DONE, RESULTDONE, END, STARTED].map(|event| mcu.get(event)), [1, 1, 0, 0]);
    assert_eq!((mcu.get(AMOUNT), word(&mcu, BUFFER)), (0, 0x1234));
    assert_eq!(mcu.sim.findings()[0].by, "the SAADC's task SAMPLE before any START");
}

/// What the document does not define or allow.
#[test]
fn what_the_document_leaves_open_is_a_fault() {
    let refuses = |channels: &[(u32, u32)], before: &[(u32, u32)], write: (u32, u32)| {
        let mut mcu = chip(channels, 2);
        for &(register, value) in before {
            mcu.set(register, value);
            if register == START {
                skip(&mut mcu, STARTING + 1);
            }
        }
        assert!(mcu.try_set(write.0, write.1).is_err(), "{write:x?} after {before:x?}");
    };
    let one = &[(VDD, 0)][..];
    let two = &[(VDD, 0), (VDD, 0)][..];
    refuses(one, &[(ENABLE, 0)], (START, 1));
    refuses(one, &[(START, 1), (STOP, 1)], (SAMPLE, 1));
    refuses(one, &[(CALIBRATEOFFSET, 1)], (SAMPLE, 1));
    refuses(one, &[(START, 1)], (START, 1));
    refuses(one, &[(START, 1)], (config(0), 0));
    refuses(one, &[(START, 1)], (ENABLE, 0));
    refuses(one, &[(MAXCNT, 0)], (START, 1));
    refuses(one, &[(PTR, 0x100)], (START, 1));
    refuses(one, &[(PTR, BUFFER + 1)], (START, 1));
    refuses(one, &[(SAMPLERATE, 1 << 12 | 79), (START, 1)], (SAMPLE, 1));
    refuses(two, &[(SAMPLERATE, 1 << 12 | 1000), (START, 1)], (SAMPLE, 1));
    refuses(two, &[(OVERSAMPLE, 1), (START, 1)], (SAMPLE, 1));
    refuses(two, &[(MAXCNT, 1), (START, 1)], (SAMPLE, 1));
    refuses(&[(0, 0)], &[(START, 1)], (SAMPLE, 1));
    for (register, value) in [
        (pselp(0), 10),
        (config(0), 6 << 16),
        (config(0), 1 << 11),
        (RESOLUTION, 4),
        (OVERSAMPLE, 9),
        (SAMPLERATE, 1 << 13),
        (MAXCNT, 0x8000),
        (ENABLE, 2),
        (SAADC + 0x640, 1),
    ] {
        refuses(one, &[], (register, value));
    }
}
