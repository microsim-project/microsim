//! What the ADC of an ATtiny1627 converts, and when. The test bench writes its
//! registers, as the program would, and drives the pins. The supply is 5 V,
//! CLK_PER 20 MHz / 6 and CLK_ADC half of that, but where a test says
//! otherwise. Section numbers are DS40002234B's.

use microsim_asm::avr_asm;
use microsim_core::ComponentFault;
use microsim_core::finding::FindingKind;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Drive::{High, HighZ, Low, Unknown};

use crate::attiny1624;
use crate::xt::chip::Config;
use crate::xt::testing::{Bench, assert_fault, config_of_32_kb, config_two, volts};

const CTRLA: u32 = 0x600;
const CTRLB: u32 = 0x601;
const CTRLC: u32 = 0x602;
const CTRLD: u32 = 0x603;
const INTCTRL: u32 = 0x604;
const INTFLAGS: u32 = 0x605;
const STATUS: u32 = 0x606;
const DBGCTRL: u32 = 0x607;
const CTRLE: u32 = 0x608;
const CTRLF: u32 = 0x609;
const COMMAND: u32 = 0x60A;
const PGACTRL: u32 = 0x60B;
const MUXPOS: u32 = 0x60C;
const MUXNEG: u32 = 0x60D;
const RESULT: u32 = 0x610;
const SAMPLE: u32 = 0x614;
const TEMP: u32 = 0x618;
const WINLT: u32 = 0x61C;
const WINHT: u32 = 0x61E;

const VREF_CTRLA: u32 = 0xA0;
const AC0_CTRLA: u32 = 0x680;
const AC0_DACREF: u32 = 0x684;
const MCLKCTRLB: u32 = 0x61;
const CHANNEL0: u32 = 0x190;
const CHANNEL1: u32 = 0x191;
const USERADC0START: u32 = 0x1A8;
const EVOUTA: u32 = 0x1A9;
const PORTA_DIR: u32 = 0x400;
/// The generators.
const RES: u8 = 0x24;
const SAMP: u8 = 0x25;
const PA4: u8 = 0x44;

const RUNSTDBY: u8 = 1 << 7;
const LOWLAT: u8 = 1 << 5;
const ENABLE: u8 = 1 << 0;
/// A TIMEBASE of 4, and some REFSEL.
const VDD: u8 = TIMEBASE << 3;
const VREFA: u8 = VDD | 2;
const INTERNAL: u8 = VDD | 4;
const TIMEBASE: u8 = 4;
const WINSRC: u8 = 1 << 3;
const TRIGOVR: u8 = 1 << 5;
const SAMPOVR: u8 = 1 << 4;
const RESOVR: u8 = 1 << 3;
const WCMP: u8 = 1 << 2;
const SAMPRDY: u8 = 1 << 1;
const RESRDY: u8 = 1 << 0;
const READY: u8 = SAMPRDY | RESRDY;
const FREERUN: u8 = 1 << 5;
const LEFTADJ: u8 = 1 << 4;
const DIFF: u8 = 1 << 7;
const STOP: u8 = 0;
const IMMEDIATE: u8 = 1;
const EVENT_TRIGGER: u8 = 4;
/// Modes.
const SINGLE_8: u8 = 0;
const SINGLE: u8 = 1 << 4;
const SERIES: u8 = 2 << 4;
const SERIES_SCALED: u8 = 3 << 4;
const BURST: u8 = 4 << 4;
const BURST_SCALED: u8 = 5 << 4;
const PGAEN: u8 = 1 << 0;
/// ADCPGASAMPDUR: 6, 15 and 20 cycles.
const HOLDS: [(u8, u64); 3] = [(0, 6), (1 << 1, 15), (2 << 1, 20)];
/// VIA.
const PGA: u8 = 1 << 6;
const GND: u8 = 0x30;
const DACREF0: u8 = 0x33;

/// Table 30-5: 10 us, in cycles of CLK_PER.
const START_UP: u64 = 10 * TIMEBASE as u64;
/// Section 30.3.3.6.1: with SAMPDUR = 0, two cycles of CLK_PER each.
const CONVERSION: u64 = 15 * 2;
/// More than one with both.
const LONG: u64 = 2 * (START_UP + CONVERSION);

/// Registers, and what is written to them.
type Writes<'a> = &'a [(u32, u8)];

const IDLE: &[u8] = avr_asm!(mcu = "attiny1627", "rjmp .-2");

/// An idle chip on 5 V whose ADC is on with VDD as its reference, and converts
/// PA1, which is at 2 V. PA2 has the event of RESRDY.
fn bench() -> Bench {
    started(Bench::two(IDLE))
}

fn started(mut mcu: Bench) -> Bench {
    mcu.volts_set(5.0);
    mcu.pin("PA1", volts(2.0));
    mcu.run_for(10);
    mcu.set(&[(PORTA_DIR, 1 << 2), (CHANNEL0, RES), (EVOUTA, 1)]);
    mcu.set(&[(CTRLC, VDD), (MUXPOS, 1), (CTRLA, ENABLE)]);
    mcu
}

fn get32(mcu: &mut Bench, addr: u32) -> u32 {
    u32::from_le_bytes([0, 1, 2, 3].map(|byte| mcu.get(addr + byte)))
}

/// Start with `command`, and read RESULT and SAMPLE after the conversion.
#[track_caller]
fn convert(mcu: &mut Bench, command: u8) -> (u32, u16) {
    mcu.put(COMMAND, command | IMMEDIATE).unwrap();
    wait(mcu);
    (get32(mcu, RESULT), mcu.get_word(SAMPLE))
}

#[track_caller]
fn wait(mcu: &mut Bench) {
    let start = mcu.cycles();
    while mcu.get(STATUS) != 0 {
        assert!(mcu.cycles() < start + 1_000_000);
        mcu.run_for(1);
    }
}

/// The cycles after which PA2 has an event, in the `cycles` after a start with
/// `command`.
fn events(mcu: &mut Bench, command: u8, cycles: u64) -> Vec<u64> {
    mcu.put(COMMAND, command | IMMEDIATE).unwrap();
    let start = mcu.cycles();
    mcu.run_for(cycles);
    let edges = mcu.edges_after("PA2", start);
    for [rise, fall] in edges.as_chunks().0 {
        // Table 30-8: a pulse of a cycle of CLK_PER.
        assert_eq!(*fall, rise + 1);
    }
    edges.into_iter().step_by(2).collect()
}

/// The kind of the finding that a conversion stops with.
#[track_caller]
fn finding(mcu: &mut Bench) -> FindingKind {
    let fault = mcu.put(COMMAND, SINGLE | IMMEDIATE).err().unwrap_or_else(|| mcu.fault());
    let ComponentFault::Finding { kind, .. } = fault else { panic!("not a finding: {fault}") };
    kind
}

#[track_caller]
fn conversion_fault(mcu: &mut Bench, command: u8, text: &str) {
    let result = mcu.put(COMMAND, command | IMMEDIATE);
    let fault = result.err().unwrap_or_else(|| mcu.fault());
    assert_fault(&fault, "ADC0", text);
}

/// Section 30.3.3.3, equation for single-ended conversions of 12 bits: VINP /
/// VREF * 4096, and for 8 bits: VINP / VREF * 256.
#[test]
fn a_single_ended_result_is_the_input_as_a_part_of_the_reference() {
    let mut mcu = bench();
    for (input, code) in [(0.0, 0), (1.25, 1024), (2.0, 1638), (4.9988, 4095), (5.0, 4095)] {
        mcu.pin("PA1", volts(input));
        mcu.run_for(1);
        assert_eq!(convert(&mut mcu, SINGLE), (code, code as u16), "{input} V");
        assert_eq!(convert(&mut mcu, SINGLE_8), (code >> 4, code as u16 >> 4), "{input} V");
    }
}

/// Section 30.3.3.3: (VINP - VINN) / VREF * 2048, and 128 with 8 bits. Tables
/// 30-3 and 30-4: RESULT and SAMPLE are sign extended.
#[test]
fn a_differential_result_is_signed() {
    let mut mcu = bench();
    mcu.put(MUXNEG, 3).unwrap();
    let cases = [
        (2.0, 2.0, 0),
        (3.0, 0.5, 1024),
        (0.5, 3.0, -1024),
        (2.0, 1.0, 409),
        (1.0, 2.0, -410),
        (5.0, 0.0, 2047),
        (0.0, 5.0, -2048),
    ];
    for (positive, negative, code) in cases {
        mcu.pin("PA1", volts(positive));
        mcu.pin("PA3", volts(negative));
        mcu.run_for(1);
        let what = format!("{positive} V and {negative} V");
        let result = convert(&mut mcu, DIFF | SINGLE);
        assert_eq!((result.0 as i32, result.1 as i16), (code, code as i16), "{what}");
        let result = convert(&mut mcu, DIFF | SINGLE_8);
        assert_eq!((result.0 as i32, result.1 as i16), (code >> 4, (code >> 4) as i16), "{what}");
    }
}

/// Section 30.5.12: GAIN, which multiplies the difference of the inputs.
#[test]
fn the_amplifier_multiplies_the_input() {
    let mut mcu = bench();
    mcu.pin("PA1", volts(0.4));
    mcu.pin("PA3", volts(0.3));
    mcu.run_for(1);
    mcu.set(&[(MUXPOS, PGA | 1), (MUXNEG, PGA | 3)]);
    for (gain, single, differential) in
        [(0, 327, 40), (1, 655, 81), (2, 1310, 163), (3, 2621, 327), (4, 4095, 655)]
    {
        mcu.put(PGACTRL, gain << 5 | 1 << 1 | PGAEN).unwrap();
        assert_eq!(convert(&mut mcu, SINGLE).0, single, "gain {gain}");
        assert_eq!(convert(&mut mcu, DIFF | SINGLE).0, differential, "gain {gain}");
    }
}

/// Section 30.5.13: VIA is the same in both registers. Without it the input is
/// not amplified.
#[test]
fn the_way_to_the_adc_is_shared_by_both_inputs() {
    let mut mcu = bench();
    mcu.put(PGACTRL, 1 << 5 | 1 << 1 | PGAEN).unwrap();
    mcu.put(MUXNEG, PGA | 3).unwrap();
    assert_eq!((mcu.get(MUXPOS), mcu.get(MUXNEG)), (PGA | 1, PGA | 3));
    assert_eq!(convert(&mut mcu, SINGLE).0, 3276);
    mcu.put(MUXPOS, 1).unwrap();
    assert_eq!((mcu.get(MUXPOS), mcu.get(MUXNEG)), (1, 3));
    assert_eq!(convert(&mut mcu, SINGLE).0, 1638);
}

/// Section 30.5.3 and table 33-22: the references, and VREFA on PA5.
#[test]
fn the_reference_is_selectable() {
    let mut mcu = bench();
    mcu.pin("PA1", volts(0.9));
    mcu.pin("PA5", volts(3.0));
    mcu.run_for(1);
    for (ctrlc, code) in [
        (VDD, 737),
        (VREFA, 1228),
        (INTERNAL, 3600),
        (INTERNAL + 1, 1800),
        (INTERNAL + 2, 1474),
        (INTERNAL + 3, 900),
    ] {
        mcu.put(CTRLC, ctrlc).unwrap();
        assert_eq!(convert(&mut mcu, SINGLE).0, code, "CTRLC {ctrlc:#x}");
    }
}

/// Table 33-21: the least VDD for each reference.
#[test]
fn a_reference_that_the_supply_is_too_low_for_faults() {
    for (reference, least) in [(0, 1.8), (1, 2.6), (2, 3.0), (3, 4.6)] {
        // Below 1.8 V, the chip is outside its range too.
        let supplies = [(least, true), (least - 0.01, false)];
        for &(supply, works) in &supplies[..if reference == 0 { 1 } else { 2 }] {
            let mut mcu = bench();
            mcu.pin("PA1", volts(0.5));
            mcu.volts_set(supply);
            mcu.put(CTRLC, INTERNAL + reference).unwrap();
            if works {
                convert(&mut mcu, SINGLE);
            } else {
                conversion_fault(&mut mcu, SINGLE, "VDD is too low for");
            }
        }
    }
}

/// Sections 30.5.13 and 30.5.14: GND, and a tenth of VDD.
#[test]
fn the_inputs_inside_the_chip_are_ground_and_a_tenth_of_the_supply() {
    let mut mcu = bench();
    mcu.put(CTRLC, INTERNAL).unwrap();
    for (input, code) in [(0, 0), (GND, 0), (0x31, 2000)] {
        mcu.put(MUXPOS, input).unwrap();
        assert_eq!(convert(&mut mcu, SINGLE).0, code, "{input:#x}");
        mcu.set(&[(MUXPOS, GND), (MUXNEG, input)]);
        let result = convert(&mut mcu, DIFF | SINGLE).0 as i32;
        assert_eq!(result, -(code as i32) / 2, "{input:#x}");
        mcu.put(MUXNEG, 0).unwrap();
    }
}

/// Section 30.5.13: DACREF0, the voltage of section 29.5.3, DACREF * VREF /
/// 256. What it is while the comparator is disabled is in no document.
#[test]
fn the_divider_of_the_comparator_is_an_input() {
    let mut mcu = bench();
    mcu.pin("PA7", Low);
    mcu.pin("PA6", Low);
    mcu.run_for(1);
    mcu.set(&[(MUXPOS, DACREF0), (VREF_CTRLA, 1), (AC0_DACREF, 128), (AC0_CTRLA, ENABLE)]);
    // 1.024 V of 5 V.
    assert_eq!(convert(&mut mcu, SINGLE).0, 838);
    mcu.put(AC0_DACREF, 64).unwrap();
    assert_eq!(convert(&mut mcu, SINGLE).0, 419);
    mcu.put(AC0_CTRLA, 0).unwrap();
    conversion_fault(&mut mcu, SINGLE, "while AC0 is disabled");
}

/// Table 3-1: each pin, where MUXNEG has those of port A only (section
/// 30.5.14).
#[test]
fn each_pin_is_an_input() {
    let pins = [
        (1, "PA1"),
        (2, "PA2"),
        (3, "PA3"),
        (4, "PA4"),
        (5, "PA5"),
        (6, "PA6"),
        (7, "PA7"),
        (8, "PB5"),
        (9, "PB4"),
        (10, "PB1"),
        (11, "PB0"),
        (12, "PC0"),
        (13, "PC1"),
        (14, "PC2"),
        (15, "PC3"),
    ];
    for (input, pin) in pins {
        let mut mcu = bench();
        mcu.set(&[(EVOUTA, 0), (PORTA_DIR, 0)]);
        mcu.pin(pin, volts(1.25));
        mcu.run_for(1);
        mcu.put(MUXPOS, input).unwrap();
        assert_eq!(convert(&mut mcu, SINGLE).0, 1024, "{pin}");
        mcu.set(&[(MUXPOS, GND), (MUXNEG, input)]);
        if input < 8 {
            assert_eq!(convert(&mut mcu, DIFF | SINGLE).0 as i32, -512, "{pin}");
        } else {
            conversion_fault(&mut mcu, DIFF | SINGLE, "a reserved input");
        }
    }
}

/// Sections 30.5.13 and 30.5.14. Table 3-1: the ATtiny1624 has no port C and no
/// PB4 and PB5.
#[test]
fn other_inputs_fault() {
    for input in [0x10, 0x34] {
        let mut mcu = bench();
        mcu.put(MUXPOS, input).unwrap();
        conversion_fault(&mut mcu, SINGLE, "a reserved input");
    }
    let mut mcu = bench();
    mcu.put(MUXNEG, 0x32).unwrap();
    conversion_fault(&mut mcu, DIFF | SINGLE, "a reserved input");
    for input in [8, 9, 12, 15] {
        let config = Config::new(attiny1624::device()).skip_start_up();
        let mut mcu = started(Bench::with(config, IDLE));
        mcu.put(MUXPOS, input).unwrap();
        conversion_fault(&mut mcu, SINGLE, "no pin");
    }
}

/// Section 30.3.3.1: the sum of 2^SAMPNUM samples, which the modes with scaling
/// reduce to 16 bits. Table 30-2.
#[test]
fn a_burst_accumulates_its_samples() {
    let mut mcu = bench();
    for sampnum in 0..=10 {
        mcu.put(CTRLF, sampnum).unwrap();
        let sum = 1638 << sampnum;
        assert_eq!(convert(&mut mcu, BURST), (sum, 1638), "{sampnum}");
        let scaled = sum >> sampnum.saturating_sub(4);
        assert_eq!(convert(&mut mcu, BURST_SCALED), (scaled, 1638), "{sampnum}");
    }
}

/// Table 30-3: the sum has its sign.
#[test]
fn a_differential_accumulation_is_signed() {
    let mut mcu = bench();
    mcu.pin("PA3", volts(3.0));
    mcu.run_for(1);
    mcu.set(&[(MUXNEG, 3), (CTRLF, 6)]);
    assert_eq!(convert(&mut mcu, DIFF | BURST).0 as i32, -410 * 64);
    assert_eq!(convert(&mut mcu, DIFF | BURST_SCALED).0 as i32, -410 * 16);
}

/// Tables 30-2 to 30-4: LEFTADJ has no effect with 8 bits, and none on RESULT
/// in the accumulations without scaling.
#[test]
fn a_left_adjusted_result_has_its_highest_bit_at_15() {
    let mut mcu = bench();
    let cases = [
        (SINGLE_8, 0, 102, 102),
        (SINGLE, 0, 1638 << 4, 1638 << 4),
        (BURST, 2, 1638 << 2, 1638 << 4),
        (BURST_SCALED, 0, 1638 << 4, 1638 << 4),
        (BURST_SCALED, 2, 1638 << 4, 1638 << 4),
        (BURST_SCALED, 4, 1638 << 4, 1638 << 4),
        (BURST_SCALED, 6, 1638 << 4, 1638 << 4),
    ];
    for (mode, sampnum, result, sample) in cases {
        mcu.put(CTRLF, LEFTADJ | sampnum).unwrap();
        assert_eq!(convert(&mut mcu, mode), (result, sample), "{mode:#x} {sampnum}");
    }
}

/// Section 30.3.3.6.1: a conversion takes SAMPDUR + 15 cycles of CLK_ADC after
/// the initialisation, or 4 fewer with 8 bits. Microchip's simulator takes half
/// a cycle of CLK_ADC and two of CLK_PER more.
#[test]
fn a_conversion_takes_fifteen_cycles_and_the_sample_duration() {
    for sampdur in [0, 1, 2, 9, 255] {
        for (mode, cycles) in [(SINGLE, 15), (SINGLE_8, 11)] {
            let mut mcu = bench();
            mcu.put(CTRLE, sampdur).unwrap();
            let expected = START_UP + 2 * (u64::from(sampdur) + cycles);
            assert_eq!(events(&mut mcu, mode, 700), [expected], "{sampdur} {mode:#x}");
        }
    }
}

/// Section 30.5.2: PRESC. All that keep CLK_ADC above 300 kHz, at 20 MHz.
#[test]
fn the_prescaler_divides_the_clock() {
    let divisions = [4, 6, 8, 10, 12, 14, 16, 20, 24, 28, 32, 40, 48, 56, 64];
    for (presc, division) in (1..).zip(divisions) {
        let mut mcu = bench();
        // CLK_PER at 20 MHz.
        mcu.set(&[(MCLKCTRLB, 0)]);
        mcu.run_for(10);
        mcu.set(&[(CTRLC, 20 << 3), (CTRLB, presc), (CTRLE, 2)]);
        assert_eq!(events(&mut mcu, SINGLE, 2000), [200 + 17 * division], "{presc}");
    }
}

/// Section 30.3.3.6.2: with the amplifier, SAMPDUR + ADCPGASAMPDUR + 15.5
/// cycles. Table 30-5: that takes 20 us to initialise.
#[test]
fn a_conversion_through_the_amplifier_takes_longer() {
    for (pgactrl, hold) in HOLDS {
        for (mode, fewer) in [(SINGLE, 0), (SINGLE_8, 4)] {
            let mut mcu = bench();
            // CLK_ADC is 833 kHz.
            mcu.set(&[(CTRLB, 1), (CTRLE, 3), (MUXPOS, PGA | 1), (PGACTRL, pgactrl | PGAEN)]);
            let expected = 2 * START_UP + 4 * (3 + hold + 15 - fewer) + 2;
            assert_eq!(events(&mut mcu, mode, 700), [expected], "{hold}");
        }
    }
}

/// Section 30.3.3.6.5: a burst has a sample each SAMPDUR + 14 cycles, and its
/// result a cycle of CLK_PER after the last.
#[test]
fn a_burst_has_a_sample_each_fourteen_cycles_and_the_sample_duration() {
    for sampdur in [0, 5] {
        let first = START_UP + 2 * (sampdur + 15);
        let period = 2 * (sampdur + 14);
        for (event, expected) in [
            (SAMP, (0..4).map(|sample| first + sample * period).collect()),
            (RES, vec![first + 3 * period + 1]),
        ] {
            let mut mcu = bench();
            mcu.set(&[(CHANNEL0, event), (CTRLE, sampdur as u8), (CTRLF, 2)]);
            assert_eq!(events(&mut mcu, BURST, 500), expected);
        }
    }
}

/// Section 30.3.3.6.6: a burst through the amplifier has one each SAMPDUR +
/// ADCPGASAMPDUR + 2 cycles. Its equation has SAMPDUR from 11 on, where section
/// 30.3.3.6 has 12.
#[test]
fn a_burst_through_the_amplifier_overlaps_its_samples() {
    for (pgactrl, hold) in HOLDS {
        let bench = |sampdur| {
            let mut mcu = bench();
            mcu.set(&[(CHANNEL0, SAMP), (CTRLB, 1), (CTRLE, sampdur), (CTRLF, 2)]);
            mcu.set(&[(MUXPOS, PGA | 1), (PGACTRL, pgactrl | PGAEN)]);
            mcu
        };
        let first = 2 * START_UP + 4 * (11 + hold + 15) + 2;
        let expected: Vec<_> = (0..4).map(|sample| first + sample * 4 * (11 + hold + 2)).collect();
        let mut mcu = bench(11);
        assert_eq!(events(&mut mcu, BURST, 1000), expected, "{hold}");
        assert_eq!(get32(&mut mcu, RESULT), 1638 * 4);
        conversion_fault(&mut bench(10), BURST, "SAMPDUR below 11");
    }
}

/// Section 30.3.3.2: in free-running mode a conversion starts as the last ends,
/// without an initialisation.
#[test]
fn free_running_conversions_follow_each_other() {
    let mut mcu = bench();
    mcu.put(CTRLF, FREERUN).unwrap();
    let expected = [1, 2, 3, 4].map(|number| START_UP + number * CONVERSION);
    assert_eq!(events(&mut mcu, SINGLE, START_UP + 4 * CONVERSION + 4), expected);
    assert_eq!(mcu.get(COMMAND), SINGLE | IMMEDIATE);
    // Each burst starts with its own sum.
    let mut mcu = bench();
    mcu.put(CTRLF, FREERUN | 1).unwrap();
    let period = 2 * (15 + 14) + 1;
    let expected = [1, 2, 3].map(|number| START_UP + number * period);
    assert_eq!(events(&mut mcu, BURST, START_UP + 3 * period + 4), expected);
    assert_eq!(get32(&mut mcu, RESULT), 1638 * 2);
}

/// Table 30-5. The time is the longest of those that the conversion needs, in
/// cycles of TIMEBASE.
#[test]
fn what_a_conversion_uses_is_initialised_first() {
    let dacref = [(MUXPOS, DACREF0), (AC0_CTRLA, ENABLE), (VREF_CTRLA, 1)];
    let cases: [(Writes, u64); 7] = [
        (&[], 10),
        (&[(CTRLC, 8 << 3)], 20),
        (&[(CTRLC, INTERNAL + 1)], 60),
        (&[(CTRLC, VREFA)], 10),
        (&[(MUXPOS, PGA | 1), (PGACTRL, 1 << 1 | PGAEN)], 20),
        (&[(PGACTRL, 1 << 1 | PGAEN)], 10),
        (&dacref, 35),
    ];
    for (writes, us) in cases {
        let mut mcu = bench();
        mcu.pin("PA5", volts(3.0));
        mcu.pin("PA7", Low);
        mcu.pin("PA6", Low);
        mcu.run_for(1);
        mcu.set(writes);
        let hold = if writes.contains(&(MUXPOS, PGA | 1)) { 2 * 15 + 1 } else { 0 };
        let expected = us * u64::from(TIMEBASE) + CONVERSION + hold;
        assert_eq!(events(&mut mcu, SINGLE, 700), [expected], "{writes:?}");
        // And again for the next.
        assert_eq!(events(&mut mcu, SINGLE, 700), [expected], "{writes:?}");
    }
}

/// Table 30-5: below 2 MHz, the ADC takes 20 cycles of CLK_PER.
#[test]
fn a_slow_clock_has_the_adc_start_in_twenty_cycles() {
    let mut mcu = bench();
    // 20 MHz / 12.
    mcu.set(&[(MCLKCTRLB, 0xA << 1 | 1)]);
    mcu.run_for(10);
    mcu.put(CTRLC, 2 << 3).unwrap();
    assert_eq!(events(&mut mcu, SINGLE, 200), [20 + CONVERSION]);
}

/// Section 30.3.3.7 and table 30-5: with LOWLAT what the settings select is
/// initialised at once, and stays on. ADCBUSY tells of it (section 30.5.7).
#[test]
fn low_latency_mode_initialises_ahead() {
    let mut mcu = bench();
    mcu.put(CTRLA, LOWLAT | ENABLE).unwrap();
    assert_eq!(mcu.get(STATUS), 1);
    mcu.run_for(START_UP);
    assert_eq!(mcu.get(STATUS), 0);
    for _ in 0..2 {
        assert_eq!(events(&mut mcu, SINGLE, 100), [CONVERSION]);
    }
    // Another reference starts anew, and so does one after that.
    for reference in [INTERNAL, INTERNAL + 1] {
        mcu.put(CTRLC, reference).unwrap();
        assert_eq!(mcu.get(STATUS), 1);
        mcu.pin("PA1", volts(0.5));
        mcu.run_for(100);
        assert_eq!(events(&mut mcu, SINGLE, 300), [6 * START_UP - 100 + CONVERSION]);
    }
    // PGAEN has the amplifier on, if it is selected or not.
    mcu.set(&[(CTRLC, VDD), (PGACTRL, 1 << 1 | PGAEN)]);
    mcu.run_for(2 * START_UP);
    assert_eq!(mcu.get(STATUS), 0);
    mcu.put(MUXPOS, PGA | 1).unwrap();
    assert_eq!(events(&mut mcu, SINGLE, 200), [CONVERSION + 31]);
}

/// Section 30.5.3: TIMEBASE is that of the initialisation, also if it is
/// written after LOWLAT, as DS40002342C section 2.3.1 advises.
#[test]
fn the_initialisation_takes_the_timebase_that_is_written_later() {
    let mut mcu = bench();
    mcu.set(&[(CTRLA, 0), (CTRLC, 0), (CTRLA, LOWLAT | ENABLE), (CTRLC, VDD)]);
    assert_eq!(mcu.get(STATUS), 1);
    assert_eq!(events(&mut mcu, SINGLE, LONG), [START_UP + CONVERSION]);
}

/// The same on an ATtiny3227.
fn bench_of_32_kb() -> Bench {
    started(Bench::with(config_of_32_kb(), avr_asm!(mcu = "attiny3227", "rjmp .-2")))
}

/// DS40002342C section 2.3.1: what is selected before LOWLAT is not waited for,
/// which "may result in a conversion starting before the initialization time
/// has ended". The ATtiny1627 does not have the erratum.
#[test]
fn with_the_erratum_low_latency_mode_has_to_come_first() {
    let selected: [Writes; 3] =
        [&[], &[(CTRLC, INTERNAL + 2)], &[(MUXPOS, PGA | 1), (PGACTRL, 1 << 1 | PGAEN)]];
    for writes in selected {
        let start = |mut mcu: Bench, is_first| {
            let lowlat = [(CTRLA, LOWLAT | ENABLE)];
            mcu.set(&[(CTRLA, 0), (CTRLC, 0)]);
            if is_first {
                mcu.set(&lowlat);
            }
            mcu.put(CTRLC, VDD).unwrap();
            mcu.set(writes);
            if !is_first {
                mcu.set(&lowlat);
            }
            mcu
        };
        convert(&mut start(bench(), false), SINGLE);
        convert(&mut start(bench_of_32_kb(), true), SINGLE);
        assert_eq!(finding(&mut start(bench_of_32_kb(), false)), FindingKind::Erratum);
        // Once the time has passed, all is well.
        let mut mcu = start(bench_of_32_kb(), false);
        mcu.run_for(6 * START_UP);
        convert(&mut mcu, SINGLE);
    }
}

/// DS40002342C section 2.3.2: the amplifier is not waited for without LOWLAT.
/// "When using the internal references, this is not an issue because of a
/// slower initialization delay."
#[test]
fn with_the_erratum_the_amplifier_needs_low_latency_mode() {
    let amplified = [(MUXPOS, PGA | 1), (PGACTRL, 1 << 1 | PGAEN)];
    for (reference, is_fine) in [(VDD, false), (INTERNAL + 2, true)] {
        for (mut mcu, has_erratum) in [(bench(), false), (bench_of_32_kb(), true)] {
            mcu.set(&amplified);
            mcu.put(CTRLC, reference).unwrap();
            if has_erratum && !is_fine {
                assert_eq!(finding(&mut mcu), FindingKind::Erratum);
            } else {
                convert(&mut mcu, SINGLE);
            }
        }
    }
}

/// Figures 30-6 and 30-7: the input is taken after SAMPDUR + 1/2 cycles of
/// CLK_ADC, or SAMPDUR + 1 with the amplifier.
#[test]
fn the_input_is_what_it_is_as_its_sampling_ends() {
    for (muxpos, start_up, taken) in [(1, START_UP, 4 * 3 + 2), (PGA | 1, 2 * START_UP, 4 * 4)] {
        for (early, code) in [(1, 819), (0, 819), (-1, 1638)] {
            let mut mcu = bench();
            mcu.set(&[(CTRLB, 1), (CTRLE, 3), (PGACTRL, 1 << 1 | PGAEN), (MUXPOS, muxpos)]);
            mcu.put(COMMAND, SINGLE | IMMEDIATE).unwrap();
            let at = (mcu.cycles() + start_up + taken).strict_sub_signed(early);
            mcu.pin_at("PA1", volts(1.0), at);
            wait(&mut mcu);
            assert_eq!(get32(&mut mcu, RESULT), code, "{early} cycles before");
        }
    }
}

/// Section 30.5.11: START. IMMEDIATE returns to STOP, as in Microchip's
/// simulator.
#[test]
fn a_command_starts_one_conversion() {
    let mut mcu = bench();
    mcu.put(COMMAND, SINGLE | IMMEDIATE).unwrap();
    assert_eq!((mcu.get(COMMAND), mcu.get(STATUS)), (SINGLE | IMMEDIATE, 1));
    mcu.run_for(START_UP + CONVERSION + 2);
    assert_eq!((mcu.get(COMMAND), mcu.get(STATUS)), (SINGLE, 0));
    assert_eq!(mcu.get(INTFLAGS), READY);
    get32(&mut mcu, RESULT);
    mcu.get(SAMPLE);
    mcu.run_for(LONG);
    assert_eq!(mcu.get(INTFLAGS), 0);
}

/// Section 30.5.11: MUXPOS_WRITE and MUXNEG_WRITE.
#[test]
fn a_write_of_an_input_starts_a_conversion() {
    for (start, register, other) in [(2, MUXPOS, MUXNEG), (3, MUXNEG, MUXPOS)] {
        let mut mcu = bench();
        mcu.put(COMMAND, SINGLE | start).unwrap();
        mcu.put(other, 1).unwrap();
        mcu.run_for(LONG);
        assert_eq!(mcu.get(INTFLAGS), 0);
        for _ in 0..2 {
            mcu.set(
                &[(MUXPOS, 1), (INTFLAGS, 0xFF)].map(|(addr, value)| {
                    if addr == MUXPOS { (register, 1) } else { (addr, value) }
                }),
            );
            mcu.run_for(LONG);
            assert_eq!((mcu.get(INTFLAGS) & READY, mcu.get(COMMAND)), (READY, SINGLE | start));
            assert_eq!(get32(&mut mcu, RESULT), 1638);
        }
    }
}

/// Section 30.5.11 and table 30-9: EVENT_TRIGGER has the rising edge of the
/// event start a conversion.
#[test]
fn an_event_starts_a_conversion() {
    let mut mcu = bench();
    mcu.pin("PA4", Low);
    mcu.run_for(1);
    mcu.set(&[(CHANNEL1, PA4), (USERADC0START, 2), (COMMAND, SINGLE)]);
    let start = mcu.cycles();
    mcu.pin_at("PA4", High, start + 10);
    mcu.pin_at("PA4", Low, start + 20);
    mcu.run_for(LONG);
    assert_eq!(mcu.get(INTFLAGS), 0);
    mcu.put(COMMAND, SINGLE | EVENT_TRIGGER).unwrap();
    for _ in 0..2 {
        let start = mcu.cycles();
        mcu.pin_at("PA4", High, start + 10);
        mcu.pin_at("PA4", Low, start + 20);
        mcu.run_for(LONG);
        assert_eq!(mcu.edges_after("PA2", start)[0], 10 + START_UP + CONVERSION);
        assert_eq!(get32(&mut mcu, RESULT), 1638);
        assert_eq!(mcu.get(COMMAND), SINGLE | EVENT_TRIGGER);
    }
}

/// Section 30.5.6: TRIGOVR, for a trigger during a conversion, which goes on.
#[test]
fn a_trigger_during_a_conversion_sets_its_flag() {
    let mut mcu = bench();
    mcu.put(COMMAND, SINGLE | IMMEDIATE).unwrap();
    let start = mcu.cycles();
    mcu.run_for(50);
    mcu.put(COMMAND, SINGLE | IMMEDIATE).unwrap();
    assert_eq!(mcu.get(INTFLAGS), TRIGOVR);
    mcu.run_for(LONG);
    assert_eq!(mcu.get(INTFLAGS), TRIGOVR | READY);
    assert_eq!(mcu.edges_after("PA2", start), [70, 71]);
    // So does an event.
    mcu.pin("PA4", Low);
    mcu.run_for(1);
    mcu.set(&[(CHANNEL1, PA4), (USERADC0START, 2), (INTFLAGS, 0xFF)]);
    mcu.put(COMMAND, SINGLE | EVENT_TRIGGER).unwrap();
    let start = mcu.cycles();
    for at in [10, 50] {
        mcu.pin_at("PA4", High, start + at);
        mcu.pin_at("PA4", Low, start + at + 5);
    }
    mcu.run_for(60);
    assert_eq!(mcu.get(INTFLAGS), TRIGOVR);
}

/// Section 30.3.3.2: clearing FREERUN has the conversion in progress be the
/// last. STOP and ENABLE stop it (sections 30.5.11 and 30.5.1).
#[test]
fn a_conversion_is_stopped() {
    for (register, value, ends) in [(CTRLF, 0, 1), (COMMAND, SINGLE | STOP, 0), (CTRLA, 0, 0)] {
        let mut mcu = bench();
        mcu.put(CTRLF, FREERUN).unwrap();
        mcu.put(COMMAND, SINGLE | IMMEDIATE).unwrap();
        mcu.run_for(START_UP + CONVERSION + 10);
        let start = mcu.cycles();
        mcu.put(register, value).unwrap();
        assert_eq!(mcu.get(STATUS), ends);
        mcu.run_for(LONG);
        assert_eq!(mcu.edges_after("PA2", start).len() as u8, 2 * ends, "{register:#x}");
        assert_eq!((mcu.get(STATUS), mcu.get(COMMAND)), (0, SINGLE));
        mcu.set(&[(CTRLF, 0), (CTRLA, ENABLE)]);
        assert_eq!(events(&mut mcu, SINGLE, LONG), [START_UP + CONVERSION]);
    }
}

/// Without ENABLE nothing starts, as in Microchip's simulator. Section 30.5.1
/// says no more than that the ADC is disabled.
#[test]
fn a_disabled_adc_does_not_convert() {
    let mut mcu = bench();
    mcu.put(CTRLA, 0).unwrap();
    assert_eq!(events(&mut mcu, SINGLE, LONG), []);
    assert_eq!((mcu.get(COMMAND), mcu.get(INTFLAGS), mcu.get(STATUS)), (SINGLE, 0, 0));
}

/// Section 30.3.3.1: a series has a conversion for each trigger, and RESULT
/// after 2^SAMPNUM of them. FREERUN has no effect (section 30.5.10).
#[test]
fn a_series_has_a_sample_for_each_trigger() {
    let mut mcu = bench();
    mcu.put(CTRLF, FREERUN | 2).unwrap();
    for _ in 0..2 {
        for number in 1..=4 {
            mcu.put(COMMAND, SERIES | IMMEDIATE).unwrap();
            mcu.run_for(LONG);
            let flags = if number == 4 { READY } else { SAMPRDY };
            assert_eq!((mcu.get(INTFLAGS), mcu.get(COMMAND)), (flags, SERIES));
            assert_eq!(mcu.get_word(SAMPLE), 1638);
        }
        assert_eq!(get32(&mut mcu, RESULT), 4 * 1638);
    }
    mcu.put(CTRLF, 6).unwrap();
    for _ in 0..64 {
        convert(&mut mcu, SERIES_SCALED);
    }
    assert_eq!(get32(&mut mcu, RESULT), 16 * 1638);
}

/// STOP between the samples of a series leaves what it has, and an aborted one
/// does not count, as in Microchip's simulator. Another mode ends the series.
/// The datasheet does not say.
#[test]
fn a_stop_leaves_a_series_its_samples() {
    let mut mcu = bench();
    mcu.put(CTRLF, 1).unwrap();
    convert(&mut mcu, SERIES);
    mcu.set(&[(COMMAND, SERIES | STOP), (COMMAND, SERIES | IMMEDIATE)]);
    mcu.run_for(20);
    mcu.put(COMMAND, SERIES | STOP).unwrap();
    assert_eq!(mcu.get(INTFLAGS), 0);
    assert_eq!(convert(&mut mcu, SERIES).0, 2 * 1638);
    convert(&mut mcu, SERIES);
    convert(&mut mcu, SINGLE);
    mcu.set(&[(INTFLAGS, 0xFF)]);
    convert(&mut mcu, SERIES);
    assert_eq!(mcu.get(INTFLAGS) & RESRDY, 0);
    convert(&mut mcu, SERIES);
    assert_eq!(get32(&mut mcu, RESULT), 2 * 1638);
}

/// The datasheet does not say what another number or sign does to the sum.
#[test]
fn a_series_keeps_its_settings() {
    let mut mcu = bench();
    mcu.put(CTRLF, 2).unwrap();
    convert(&mut mcu, SERIES);
    assert_fault(&mcu.put(CTRLF, 1).unwrap_err(), "ADC0", "within a series");
    let fault = mcu.put(COMMAND, DIFF | SERIES | IMMEDIATE).unwrap_err();
    assert_fault(&fault, "ADC0", "within a series");
    mcu.set(&[(COMMAND, SINGLE), (CTRLF, 1)]);
}

/// Section 30.5.6: reading RESULT and SAMPLE clears their flags, and so does
/// writing a 1. In Microchip's simulator the lowest byte does it.
#[test]
fn a_read_clears_the_flag() {
    let mut mcu = bench();
    for (register, flag) in [(RESULT, RESRDY), (SAMPLE, SAMPRDY)] {
        mcu.put(COMMAND, SINGLE | IMMEDIATE).unwrap();
        mcu.run_for(LONG);
        mcu.get(register + 1);
        assert_eq!(mcu.get(INTFLAGS), READY);
        mcu.get(register);
        assert_eq!(mcu.get(INTFLAGS), READY & !flag);
        mcu.put(INTFLAGS, flag).unwrap();
        assert_eq!(mcu.get(INTFLAGS), READY & !flag);
        mcu.put(INTFLAGS, READY).unwrap();
        assert_eq!(mcu.get(INTFLAGS), 0);
        mcu.get(RESULT);
        mcu.get(SAMPLE);
    }
}

/// Section 30.5.6: RESOVR and SAMPOVR, for one that is overwritten before it
/// was read. Clearing RESRDY is no read, as in Microchip's simulator.
#[test]
fn an_unread_result_that_is_overwritten_sets_its_flag() {
    let cases: [(&[u32], u8); 4] = [
        (&[RESULT, SAMPLE], 0),
        (&[RESULT], SAMPOVR),
        (&[SAMPLE], RESOVR),
        (&[], SAMPOVR | RESOVR),
    ];
    for (reads, flags) in cases {
        let mut mcu = bench();
        mcu.put(COMMAND, SINGLE | IMMEDIATE).unwrap();
        mcu.run_for(LONG);
        for &register in reads {
            mcu.get(register);
        }
        mcu.put(INTFLAGS, 0xFF).unwrap();
        mcu.put(COMMAND, SINGLE | IMMEDIATE).unwrap();
        mcu.run_for(LONG);
        assert_eq!(mcu.get(INTFLAGS), READY | flags, "{reads:x?}");
    }
}

/// Section 30.5.4: WINCM, for a result below WINLT, above WINHT, inside and
/// outside. The thresholds are not part of any but the outside's opposite.
#[test]
fn the_window_comparator_compares_the_result() {
    let modes = [
        (0, [false; 5]),
        (1, [true, false, false, false, false]),
        (2, [false, false, false, false, true]),
        (3, [false, false, true, false, false]),
        (4, [true, false, false, false, true]),
    ];
    let codes = [1000, 1100, 1200, 1300, 1400];
    let mut mcu = bench();
    mcu.put_word(WINLT, 1100);
    mcu.put_word(WINHT, 1300);
    assert_eq!((mcu.get_word(WINLT), mcu.get_word(WINHT)), (1100, 1300));
    for source in [0, WINSRC] {
        for (mode, expected) in modes {
            mcu.put(CTRLD, source | mode).unwrap();
            for (code, expected) in codes.into_iter().zip(expected) {
                mcu.pin("PA1", volts(f64::from(code) * 5.0 / 4096.0 + 0.0002));
                mcu.run_for(1);
                assert_eq!(convert(&mut mcu, SINGLE).0, code);
                let flags = mcu.get(INTFLAGS);
                assert_eq!(flags & WCMP != 0, expected, "{code} in mode {mode}");
                mcu.put(INTFLAGS, 0xFF).unwrap();
            }
        }
    }
}

/// Section 30.5.4: WINSRC has the samples of an accumulation compared. Sections
/// 30.5.17 and 30.5.18: the thresholds are signed if the results are.
#[test]
fn the_window_comparator_compares_signed_samples() {
    let mut mcu = bench();
    mcu.pin("PA3", volts(3.0));
    mcu.run_for(1);
    mcu.set(&[(MUXNEG, 3), (CTRLF, 2)]);
    // A sample is -410, and the result -1640.
    for (source, low, matches) in
        [(0, -1639, true), (0, -1640, false), (WINSRC, -409, true), (WINSRC, -410, false)]
    {
        mcu.put(CTRLD, source | 1).unwrap();
        mcu.put_word(WINLT, low as u16);
        convert(&mut mcu, DIFF | BURST);
        assert_eq!(mcu.get(INTFLAGS) & WCMP != 0, matches, "{source} {low}");
        mcu.put(INTFLAGS, 0xFF).unwrap();
    }
}

/// Table 30-8: WCMP is an event too.
#[test]
fn a_match_is_an_event() {
    let mut mcu = bench();
    mcu.put(CHANNEL0, 0x26).unwrap();
    mcu.put_word(WINHT, 1000);
    mcu.put(CTRLD, 2).unwrap();
    assert_eq!(events(&mut mcu, SINGLE, LONG), [START_UP + CONVERSION]);
    mcu.put(CTRLD, 1).unwrap();
    assert_eq!(events(&mut mcu, SINGLE, LONG), []);
}

/// Table 8-2 and section 30.3.5: a vector for the errors, one for RESRDY and
/// one for SAMPRDY. WINSRC selects that of WCMP. INTCTRL enables each.
#[test]
fn the_flags_request_three_interrupts() {
    let program = avr_asm!(
        mcu = "attiny1627",
        "jmp main
        .org 4 * 21
        jmp error
        .org 4 * 22
        jmp result
        .org 4 * 23
        jmp sample
        .org 4 * 30
        error: inc r20
        rjmp clear
        result: inc r21
        rjmp clear
        sample: inc r22
        clear: ldi r16, 0xFF
        sts 0x605, r16
        reti
        main: sei
        rjmp .-2"
    );
    let cases = [
        (RESRDY, 0, [0, 1, 0]),
        (SAMPRDY, 0, [0, 0, 1]),
        (WCMP, 0, [0, 1, 0]),
        (WCMP, WINSRC, [0, 0, 1]),
        (TRIGOVR, 0, [1, 0, 0]),
        (SAMPOVR, 0, [1, 0, 0]),
        (RESOVR, 0, [1, 0, 0]),
        (0, 0, [0, 0, 0]),
    ];
    for (enabled, source, expected) in cases {
        let mut mcu = started(Bench::two(program));
        mcu.put(CTRLD, source | 2).unwrap();
        // One that nobody reads, and one with a second trigger.
        mcu.put(COMMAND, SINGLE | IMMEDIATE).unwrap();
        mcu.run_for(LONG);
        mcu.set(&[(INTFLAGS, 0xFF), (INTCTRL, enabled)]);
        mcu.set(&[(COMMAND, SINGLE | IMMEDIATE), (COMMAND, SINGLE | IMMEDIATE)]);
        mcu.run_for(LONG);
        assert_eq!([20, 21, 22].map(|register| mcu.r(register)), expected, "{enabled:#x}");
    }
}

/// Section 30.3.3.8: the lowest byte of RESULT has the others kept in TEMP, and
/// so has that of the 16-bit registers.
#[test]
fn the_result_is_read_as_one() {
    let mut mcu = bench();
    mcu.put(CTRLF, 10).unwrap();
    convert(&mut mcu, BURST);
    let bytes = (1638_u32 << 10).to_le_bytes();
    assert_eq!(mcu.get(RESULT), bytes[0]);
    mcu.put(MUXPOS, GND).unwrap();
    mcu.put(COMMAND, BURST | IMMEDIATE).unwrap();
    mcu.run_for(100_000);
    assert_eq!([1, 2, 3].map(|byte| mcu.get(RESULT + byte)), bytes[1..]);
    assert_eq!([0, 1, 2].map(|byte| mcu.get(TEMP + byte)), bytes[1..]);
    assert_eq!(get32(&mut mcu, RESULT), 0);
    // A threshold is written as its high byte is.
    mcu.set(&[(WINLT, 0x34)]);
    assert_eq!((mcu.get(TEMP), mcu.get_word(WINLT)), (0x34, 0));
    mcu.set(&[(WINLT, 0x34), (WINLT + 1, 0x12)]);
    assert_eq!(mcu.get_word(WINLT), 0x1234);
}

/// Section 30.4: the values after reset, and the bits that are there.
#[test]
fn the_registers_keep_what_is_written() {
    let mut mcu = Bench::two(IDLE);
    let registers = [
        (CTRLA, 0, 0xFF, 0xA1),
        (CTRLB, 0, 0xFF, 0x0F),
        (CTRLC, 0, 0xFF, 0xFF),
        (CTRLD, 0, 0xFC, 0x0C),
        (INTCTRL, 0, 0xFF, 0x3F),
        (DBGCTRL, 0, 0xFF, 0x01),
        (CTRLE, 0, 0xFF, 0xFF),
        (CTRLF, 0, 0xFA, 0x3A),
        (COMMAND, 0, 0xDC, 0xD4),
        (PGACTRL, 4, 0x9D, 0x9D),
        (MUXPOS, 0, 0x7F, 0x7F),
        (MUXNEG, 0, 0x7F, 0x7F),
        (TEMP, 0, 0xA5, 0xA5),
        (TEMP + 1, 0, 0xA5, 0xA5),
        (TEMP + 2, 0, 0xA5, 0xA5),
    ];
    for (register, reset, _, _) in registers {
        assert_eq!(mcu.get(register), reset, "{register:#x}");
    }
    for (register, _, written, kept) in registers {
        mcu.put(register, written).unwrap();
        assert_eq!(mcu.get(register), kept, "{register:#x}");
    }
    assert!(mcu.read(0x619 + 2, Size::Byte).is_err());
}

/// What the register descriptions of section 30.5 reserve, or have as read
/// only.
#[test]
fn reserved_settings_fault() {
    let mut mcu = bench();
    let reserved = [
        (CTRLC, 1, "reference"),
        (CTRLC, 3, "reference"),
        (CTRLD, 5, "window"),
        (CTRLF, 11, "samples"),
        (COMMAND, 6 << 4, "mode"),
        (COMMAND, 5, "start"),
        (PGACTRL, 5 << 5, "gain"),
        (PGACTRL, 3 << 1, "ADCPGASAMPDUR"),
        (MUXPOS, 2 << 6, "VIA"),
        (MUXNEG, 3 << 6, "VIA"),
        (STATUS, 1, "status"),
        (RESULT, 1, "a write of the ADC's result"),
        (SAMPLE + 1, 1, "a write of the ADC's result"),
    ];
    for (register, value, text) in reserved {
        assert_fault(&mcu.put(register, value).unwrap_err(), "ADC0", text);
    }
    mcu.put(MUXPOS, PGA | 1).unwrap();
    conversion_fault(&mut mcu, SINGLE, "PGAEN clear");
}

/// Section 30.3.3.5: "Changing any of these while a conversion is ongoing will
/// corrupt the output". The datasheet does not say what else a change does.
#[test]
fn changing_the_settings_during_a_conversion_faults() {
    let writes = [
        (CTRLB, 1),
        (CTRLC, INTERNAL),
        (CTRLE, 1),
        (CTRLF, 1),
        (CTRLF, LEFTADJ),
        (PGACTRL, PGAEN),
        (MUXPOS, 2),
        (MUXNEG, 2),
        (COMMAND, SINGLE_8 | IMMEDIATE),
        (COMMAND, DIFF | SINGLE | EVENT_TRIGGER),
    ];
    let mut mcu = bench();
    mcu.put(COMMAND, SINGLE | IMMEDIATE).unwrap();
    for (register, value) in writes {
        let fault = mcu.put(register, value).unwrap_err();
        assert_fault(&fault, "ADC0", "settings during a conversion");
    }
    // The same values, and what is used at the end, are fine.
    mcu.set(&[(MUXPOS, 1), (CTRLC, VDD), (CTRLD, 2), (INTCTRL, 0), (WINHT, 0), (WINHT + 1, 1)]);
    mcu.run_for(LONG);
    assert_eq!(mcu.get(INTFLAGS), READY | WCMP);
}

/// A voltage that nobody knows is a finding, and so is reading what came of it.
#[test]
fn an_unknown_voltage_is_a_finding() {
    for (drive, expected) in
        [(HighZ, FindingKind::FloatingInput), (Unknown, FindingKind::UnknownInput)]
    {
        for (pin, ctrlc) in [("PA1", VDD), ("PA5", VREFA)] {
            let mut mcu = bench();
            mcu.pin(pin, drive);
            mcu.put(CTRLC, ctrlc).unwrap();
            assert_eq!(finding(&mut mcu), expected, "{pin}");
        }
    }
    for register in [RESULT, SAMPLE] {
        let mut mcu = bench();
        mcu.sim.allow(FindingKind::FloatingInput);
        mcu.pin("PA1", HighZ);
        mcu.put(COMMAND, SINGLE | IMMEDIATE).unwrap();
        mcu.run_for(LONG);
        assert!(mcu.read(register, Size::Byte).is_err());
        let kinds: Vec<_> = mcu.sim.findings().iter().map(|finding| finding.kind).collect();
        assert_eq!(kinds, [FindingKind::FloatingInput, FindingKind::UndefinedRegister]);
    }
}

/// Table 33-25: CLK_ADC is from 300 kHz to 6 MHz, or to 3 MHz with an internal
/// reference. Section 30.5.12: PGABIASSEL is for up to 6, 4, 2.5 and 1.25 MHz,
/// and ADCPGASAMPDUR for up to 1.25, 5 and 6 MHz.
#[test]
fn a_clock_out_of_range_is_a_finding() {
    let pga = (MUXPOS, PGA | 1);
    // By PRESC, from a CLK_PER of 20 MHz.
    let cases: [(u8, Writes, bool); 13] = [
        (0, &[], false),
        (1, &[], true),
        (2, &[(CTRLC, 20 << 3 | 5)], false),
        (3, &[(CTRLC, 20 << 3 | 5)], true),
        (1, &[pga, (PGACTRL, 2 << 1 | PGAEN)], true),
        (1, &[pga, (PGACTRL, 1 << 3 | 2 << 1 | PGAEN)], false),
        (2, &[pga, (PGACTRL, 1 << 3 | 2 << 1 | PGAEN)], true),
        (2, &[pga, (PGACTRL, 2 << 3 | 2 << 1 | PGAEN)], false),
        (3, &[pga, (PGACTRL, 2 << 3 | 2 << 1 | PGAEN)], true),
        (6, &[pga, (PGACTRL, 3 << 3 | 2 << 1 | PGAEN)], false),
        (7, &[pga, (PGACTRL, 3 << 3 | 2 << 1 | PGAEN)], true),
        (6, &[pga, (PGACTRL, PGAEN)], false),
        (7, &[pga, (PGACTRL, PGAEN)], true),
    ];
    for (presc, writes, works) in cases {
        let mut mcu = bench();
        mcu.set(&[(MCLKCTRLB, 0)]);
        mcu.run_for(10);
        mcu.set(&[(CTRLC, 20 << 3), (CTRLB, presc)]);
        mcu.set(writes);
        if works {
            convert(&mut mcu, SINGLE);
        } else {
            assert_eq!(finding(&mut mcu), FindingKind::ClockFrequency, "{presc} {writes:?}");
        }
    }
    // 3.33 MHz / 12 is 278 kHz.
    let mut mcu = bench();
    mcu.put(CTRLB, 5).unwrap();
    assert_eq!(finding(&mut mcu), FindingKind::ClockFrequency);
}

/// Section 30.5.3: TIMEBASE is the cycles of CLK_PER that are 1 us or longer.
#[test]
fn a_timebase_of_less_than_a_microsecond_is_a_finding() {
    let mut mcu = bench();
    mcu.put(CTRLC, 3 << 3).unwrap();
    assert_eq!(finding(&mut mcu), FindingKind::SetupTime);
}

/// A program that waits for a write to GPIOR2 and sleeps with the SLPCTRL.CTRLA
/// of GPIOR0. Its interrupt handler counts in r20 and clears the flag.
const SLEEPS: &[u8] = avr_asm!(
    mcu = "attiny1627",
    "jmp main
    .org 4 * 22
    ldi r16, 0xFF
    sts 0x605, r16
    inc r20
    reti
    .org 4 * 30
    main: sbis 0x1E, 0
    rjmp main
    in r17, 0x1C
    sts 0x50, r17
    sei
    sleep
    rjmp .-2"
);

/// Start with `command`, and sleep in `mode`.
fn sleeper(mode: u8, ctrla: u8, ctrlf: u8, command: u8) -> Bench {
    let mut mcu = started(Bench::two(SLEEPS));
    mcu.pin("PA4", Low);
    mcu.run_for(1);
    mcu.set(&[(CHANNEL1, PA4), (USERADC0START, 2)]);
    mcu.set(&[(0x1C, mode << 1 | 1), (CTRLA, ctrla), (CTRLF, ctrlf), (INTCTRL, RESRDY)]);
    mcu.set(&[(COMMAND, command), (0x1E, 1)]);
    mcu
}

const IDLE_MODE: u8 = 0;
const STANDBY: u8 = 1;
const POWER_DOWN: u8 = 2;

/// Section 30.3.6: the ADC goes on in idle mode, and in standby mode with
/// RUNSTDBY, and wakes the chip.
#[test]
fn a_conversion_wakes_the_chip() {
    for (mode, ctrla) in [(IDLE_MODE, ENABLE), (STANDBY, RUNSTDBY | ENABLE)] {
        let mut mcu = sleeper(mode, ctrla, 0, SINGLE | IMMEDIATE);
        mcu.run_for(40);
        assert!(mcu.sleeps());
        // The clock still runs, so the oscillator has not to start.
        mcu.run_for(60);
        assert_eq!((mcu.sleeps(), mcu.r(20)), (false, 1), "mode {mode}");
    }
}

/// Section 30.3.6: RUNSTDBY has the ADC take events in standby mode.
#[test]
fn an_event_starts_a_conversion_in_standby_mode() {
    for (ctrla, expected) in [(RUNSTDBY | ENABLE, 1), (ENABLE, 0)] {
        let mut mcu = sleeper(STANDBY, ctrla, 0, SINGLE | EVENT_TRIGGER);
        mcu.run_for(100);
        assert!(mcu.sleeps());
        mcu.pin("PA4", High);
        mcu.run_for(200);
        assert_eq!(mcu.r(20), expected, "CTRLA {ctrla:#x}");
    }
}

/// Section 30.3.6: in standby mode without RUNSTDBY the ADC finishes the
/// conversion first. How the chip sleeps then, it does not say.
#[test]
fn standby_mode_during_a_conversion_faults() {
    let mut mcu = sleeper(STANDBY, ENABLE, 0, SINGLE | IMMEDIATE);
    assert_fault(&mcu.fault(), "ADC0", "standby mode during a conversion");
}

/// Section 30.3.6: in power-down mode the ADC stops.
#[test]
fn power_down_mode_aborts_a_conversion() {
    let mut mcu = sleeper(POWER_DOWN, RUNSTDBY | ENABLE, 0, SINGLE | IMMEDIATE);
    mcu.run_for(LONG);
    assert!(mcu.sleeps());
    assert_eq!((mcu.get(STATUS), mcu.get(INTFLAGS), mcu.get(COMMAND)), (0, 0, SINGLE));
}

/// DS80000902F section 2.3.1: in free-running mode the ADC runs on in standby
/// mode without RUNSTDBY too, and in that mode and with LOWLAT it does not
/// interrupt. Section 30.3.6 has the ADC stop, and wake the chip with RUNSTDBY.
#[test]
fn a_free_running_adc_runs_on_in_standby_mode_without_its_interrupt() {
    for ctrla in [ENABLE, RUNSTDBY | ENABLE] {
        let mut mcu = sleeper(STANDBY, ctrla, FREERUN, SINGLE | IMMEDIATE);
        mcu.run_for(60);
        let start = mcu.cycles();
        mcu.run_for(10 * CONVERSION);
        assert!(mcu.sleeps());
        assert_eq!(mcu.r(20), 0);
        assert_eq!(mcu.edges_after("PA2", start).len(), 20);
    }
    let ctrla = RUNSTDBY | LOWLAT | ENABLE;
    let mut mcu = sleeper(STANDBY, ctrla, 0, SINGLE | IMMEDIATE);
    mcu.run_for(LONG);
    assert!(mcu.sleeps());
    assert_eq!((mcu.get(INTFLAGS), mcu.r(20)), (READY, 0));
}

// ---- temperature sensor ----

const TEMPSENSE: u8 = 0x32;
/// SAMPDUR for 32 us at a CLK_ADC of 1.67 MHz.
const SAMPDUR: u8 = 54;

/// An idle chip at `celsius` whose ADC is set up by the steps of section
/// 30.3.3.7, with SAMPDUR at `sampdur`.
fn thermometer(celsius: f64, sampdur: u8) -> Bench {
    let mut mcu = started(Bench::with(config_two().temperature(celsius), IDLE));
    mcu.set(&[(CTRLC, INTERNAL), (MUXPOS, TEMPSENSE), (CTRLE, sampdur)]);
    mcu
}

/// Section 30.3.3.7: the ten upper bits of the result and the calibration in
/// the signature row give the temperature in kelvin, by the code there.
#[test]
fn the_temperature_sensor_gives_the_temperature_with_its_calibration() {
    for celsius in [-40.0, 0.0, 25.0, 85.0, 125.0] {
        let mut mcu = thermometer(celsius, SAMPDUR);
        let reading = (convert(&mut mcu, SINGLE).0 >> 2) as i32;
        let (gain, offset) = (mcu.get(0x1120), mcu.get(0x1121) as i8);
        let mut temp = (reading - i32::from(offset)) as u32;
        temp *= u32::from(gain);
        temp += 0x80;
        temp >>= 8;
        let error = f64::from(temp) - (celsius + 273.15);
        assert!(error.abs() < 0.8, "{celsius}: {error}");
    }
}

/// Section 30.3.3.6: "Selecting Tempsense as input and using VDD as the
/// reference will give a 35 us initialization time. Using the Tempsense with
/// the 1.024V internal reference will result in a 60 us initialization time."
#[test]
fn the_temperature_sensor_is_initialised_first() {
    for (reference, us) in [(VDD, 35), (INTERNAL, 60)] {
        let mut mcu = thermometer(25.0, SAMPDUR);
        mcu.put(CTRLC, reference).unwrap();
        let expected = us * u64::from(TIMEBASE) + CONVERSION + 2 * u64::from(SAMPDUR);
        assert_eq!(events(&mut mcu, SINGLE, 700), [expected]);
    }
}

/// Section 30.3.3.7: SAMPDUR is to be "a value >= 32 us x fCLK_ADC". A sample
/// has half a cycle more (section 30.3.3.6), so that 53 are enough.
#[test]
fn a_short_sample_of_the_temperature_sensor_is_a_finding() {
    for (sampdur, findings) in [(52, 1), (53, 0)] {
        let mut mcu = thermometer(25.0, sampdur);
        mcu.sim.allow(FindingKind::SetupTime);
        convert(&mut mcu, SINGLE);
        assert_eq!(mcu.sim.findings().len(), findings);
    }
}

#[test]
fn the_temperature_sensor_without_a_temperature_faults() {
    let mut mcu = bench();
    mcu.set(&[(MUXPOS, TEMPSENSE), (CTRLE, SAMPDUR)]);
    conversion_fault(&mut mcu, SINGLE, "without a temperature for it to read");
}
