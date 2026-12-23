//! The differential channels of table 26-4, and AREF as the reference.

use super::*;
use crate::testing::aref;

/// The conversion of `mux`, MUX5:0, with `admux`'s REFS, with each pin at its
/// volts and AREF at `aref_volts` if it is given, and the kinds of the
/// findings.
fn converted(
    mux: u8,
    refs: u8,
    pins: &[(&str, f64)],
    aref_volts: Option<f64>,
) -> (u16, Vec<FindingKind>) {
    let board = if aref_volts.is_some() { board().aref() } else { board() };
    let adcsrb = if mux & 0x20 != 0 { MUX5 } else { 0 };
    let mut mcu = chip(board, CONVERT, ADEN | ADSC | BY_128, refs | mux & MUX, adcsrb);
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    if let Some(volts) = aref_volts {
        let (net, gnd) = (aref(&mcu, device()), mcu.rails.gnd);
        mcu.sim.add_source(net, gnd, volts);
    }
    step_to(&mut mcu, CONVERT, "read");
    (read(&mcu), kinds(&mcu))
}

/// Table 26-3: REFS 00 takes AREF as the reference. Section 26.7: the result
/// is VIN · 1024 / VREF, so 1 V against 2.5 V is 409.6, which reads as 409.
#[test]
fn refs_00_takes_the_voltage_of_aref_as_the_reference() {
    assert_eq!(converted(0, AREF, &[("PF0", 1.0)], Some(2.5)), (409, vec![]));
}

/// With nothing on AREF, the reference is noise: a finding, and a result
/// whose value is not known, which reading ADCL and ADCH reports.
#[test]
fn a_conversion_against_aref_with_nothing_on_it_is_a_finding() {
    let (_, kinds) = converted(0, AREF, &[("PF0", 1.0)], None);
    let undefined = FindingKind::UndefinedRegister;
    assert_eq!(kinds, [FindingKind::FloatingInput, undefined, undefined]);
}

/// Section 26.7: a differential result is (VPOS - VNEG) · 512 / VREF, from
/// 0x200 to 0x1FF in two's complement. With AVCC at 5 V, 1 V is 102.4, which
/// reads as 102, and -1 V as -102.4, which reads as -103, 0x399.
#[test]
fn a_differential_result_is_the_difference_in_512ths_of_the_reference() {
    let adc0_adc1 = 0b01_0000;
    let both = |adc0, adc1| [("PF0", adc0), ("PF1", adc1)];
    assert_eq!(converted(adc0_adc1, AVCC, &both(2.0, 1.0), None).0, 102);
    assert_eq!(converted(adc0_adc1, AVCC, &both(1.0, 2.0), None).0, 0x399);
}

/// Table 26-2: a difference beyond VREF / GAIN reads as 0x1FF, and one below
/// -VREF / GAIN as 0x200.
#[test]
fn a_differential_result_beyond_the_reference_is_0x1ff_or_0x200() {
    let adc0_adc1 = 0b01_0000;
    let both = |adc0, adc1| [("PF0", adc0), ("PF1", adc1)];
    assert_eq!(converted(adc0_adc1, AVCC, &both(5.0, 0.0), None).0, 0x1FF);
    assert_eq!(converted(adc0_adc1, AVCC, &both(0.0, 5.0), None).0, 0x200);
}

/// Table 26-4: the gains of 10 and 200 multiply the difference. With AVCC at
/// 5 V, 50 mV times 10 is 51.2, and 2 mV times 200 40.96.
#[test]
fn the_gain_multiplies_the_difference() {
    let adc1_adc0 = |gain_200: bool| 0b00_1001 | u8::from(gain_200) << 1;
    let pins = [("PF0", 1.0), ("PF1", 1.05)];
    assert_eq!(converted(adc1_adc0(false), AVCC, &pins, None).0, 51);
    let pins = [("PF0", 1.0), ("PF1", 1.002)];
    assert_eq!(converted(adc1_adc0(true), AVCC, &pins, None).0, 40);
}

/// Table 26-4: with MUX5 set, the same pairs are of ADC8 to ADC15, on PK0 to
/// PK7. 101011 is ADC9 against ADC8, times 200.
#[test]
fn mux5_takes_the_pairs_of_adc8_to_adc15() {
    let pins = [("PK0", 1.0), ("PK1", 1.002), ("PF0", 0.0), ("PF1", 5.0)];
    assert_eq!(converted(0b10_1011, AVCC, &pins, None).0, 40);
}

/// Table 26-4, every differential channel: MUX5:0, the positive input, the
/// negative input and the gain.
#[test]
fn each_differential_channel_has_its_inputs_and_gain() {
    let mut table: Vec<(u8, usize, usize, f64)> = vec![
        (0b00_1000, 0, 0, 10.0),
        (0b00_1001, 1, 0, 10.0),
        (0b00_1010, 0, 0, 200.0),
        (0b00_1011, 1, 0, 200.0),
        (0b00_1100, 2, 2, 10.0),
        (0b00_1101, 3, 2, 10.0),
        (0b00_1110, 2, 2, 200.0),
        (0b00_1111, 3, 2, 200.0),
    ];
    table.extend((0..8).map(|positive| (0b01_0000 + positive as u8, positive, 1, 1.0)));
    table.extend((0..6).map(|positive| (0b01_1000 + positive as u8, positive, 2, 1.0)));
    let high = table.iter().map(|&(mux, p, n, gain)| (mux | 0x20, p + 8, n + 8, gain));
    let high: Vec<_> = high.collect();
    table.extend(high);
    assert_eq!(table.len(), 44);
    let mut mcu = chip(board(), RUN, 0, 0, 0);
    for (mux, positive, negative, gain) in table {
        mcu.write(ADCSRB.into(), Size::Byte, u32::from(mux & 0x20) >> 2).unwrap();
        mcu.write(ADMUX.into(), Size::Byte, u32::from(mux & MUX)).unwrap();
        let input = adc(&mcu, |regs| regs.input().unwrap());
        assert_eq!(input, Input::Differential { positive, negative, gain }, "MUX5:0 {mux:#08b}");
    }
}

/// Convert ADC0 against ADC1 once from ADEN, then after r20 times 3 cycles
/// write ADCSRA from r19.
const AGAIN_AFTER: &[u8] = avr_asm!(
    mcu = "atmega2560",
    "
        sts ADMUX, r17
        sts ADCSRA, r16
    first:
        lds r21, ADCSRA
        sbrs r21, ADIF
        rjmp first
    wait:
        dec r20
        brne wait
        sts ADCSRA, r19
    written:
        .rept 1000
        nop
        .endr
    halt:
        rjmp halt
    "
);

/// ADC0 against ADC1 with gain 1, MUX5:0 0b010000 (table 26-4).
const ADC0_ADC1: u8 = 0b1_0000;

/// Section 26.4.1: differential conversions "are synchronized to the internal
/// clock CKADC2 equal to half the ADC clock", and take 13 cycles of the ADC's
/// clock from the next if CKADC2 is low then, and 14 if it is high. An
/// ATmega2560 on an Elegoo Mega 2560 board (`tests/firmware/analog-edges.c`)
/// has CKADC2 rise two cycles of the ADC's clock apart from the write of ADEN,
/// and starts the conversion at the edge of the ADC's clock after the first
/// rise after the write of ADSC. So it takes 15 cycles from the next edge for
/// a write in the half cycle up to a rise.
#[test]
fn a_differential_conversion_starts_after_a_rise_of_ckadc2() {
    let mut phases = Vec::new();
    for loops in 1..=32 {
        let mut mcu = chip(board(), AGAIN_AFTER, ADEN | ADSC | BY_16, AVCC | ADC0_ADC1, 0);
        mcu.cpu.r[19] = ADEN | ADSC | ADIF | BY_16;
        mcu.cpu.r[20] = loops;
        hold(&mut mcu, "PF0", 2.0);
        hold(&mut mcu, "PF1", 1.0);
        // The write is at the edge that ends STS, the label's.
        let written = step_to(&mut mcu, AGAIN_AFTER, "written") - enabled_at(&mcu);
        let rise = (written / 32 + 1) * 32;
        let end = until_adif(&mut mcu) - SEEN_AFTER - enabled_at(&mcu);
        assert_eq!(end, rise + 8 + 13 * 16, "ADSC {written} after ADEN");
        let next = 8 + (written + 8).div_ceil(16) * 16 - 16;
        let cycles = (end - next) / 16;
        let expected = match written % 32 {
            0..=8 => 15,
            9..=24 => 14,
            _ => 13,
        };
        assert_eq!(cycles, expected, "ADSC {written} after ADEN, from the next edge");
        phases.push(written % 32);
    }
    phases.sort_unstable();
    phases.dedup();
    assert_eq!(phases.len(), 32, "each phase of CKADC2");
}

/// The first differential conversion since ADEN is synchronised to CKADC2 as
/// well, on an ATmega2560 on an Elegoo Mega 2560 board
/// (`tests/firmware/first-differential.c`): with ADEN and ADSC written at
/// once, CKADC2 first rises two cycles of the ADC's clock later, and the
/// conversion takes 25 cycles from the edge after that, where a single ended
/// one starts at the first edge.
#[test]
fn the_first_differential_conversion_starts_after_a_rise_of_ckadc2() {
    for (admux, start) in [(AVCC | GND, 8), (AVCC | ADC0_ADC1, 32 + 8)] {
        let mut mcu = chip(board(), RUN, ADEN | ADSC | BY_16, admux, 0);
        hold(&mut mcu, "PF0", 2.0);
        hold(&mut mcu, "PF1", 1.0);
        let end = until_adif(&mut mcu) - SEEN_AFTER - enabled_at(&mcu);
        assert_eq!(end, start + 25 * 16, "ADMUX {admux:#04x}");
    }
}

/// Section 26.4.1: "all automatically started (that is, all but the first)
/// Free Running conversions will take 14 ADC clock cycles". So they do on an
/// ATmega2560 on an Elegoo Mega 2560 board (`tests/firmware/analog-edges.c`),
/// though the note of table 26-6 has it that "Free running mode cannot be used
/// for differential channels".
#[test]
fn free_running_differential_conversions_take_14_cycles_of_the_adcs_clock() {
    let mut mcu = chip(board(), RUN, ADEN | ADSC | ADATE | BY_16, AVCC | ADC0_ADC1, 0);
    let source = hold(&mut mcu, "PF0", 2.0);
    hold(&mut mcu, "PF1", 1.0);
    let first = until_adif(&mut mcu);
    assert_eq!(adc(&mcu, |regs| regs.result), Some(102));
    mcu.sim.set_source(source, 3.0);
    while adc(&mcu, |regs| regs.result) != Some(204) {
        mcu.step().unwrap();
    }
    assert_eq!(mcu.cycles() - first, 14 * 16);
}

/// Table 31-10: the ADC's clock for the differential channels is 50 to 200
/// kHz. clk / 16 is 1 MHz, which table 31-9 allows a single ended one.
#[test]
fn a_differential_conversion_outside_50_to_200_khz_is_a_finding() {
    let mut mcu = chip(board(), CONVERT, ADEN | ADSC | BY_16, AVCC | 0b1_0000, 0);
    hold(&mut mcu, "PF0", 2.0);
    hold(&mut mcu, "PF1", 1.0);
    step_to(&mut mcu, CONVERT, "read");
    assert_eq!(kinds(&mcu), [FindingKind::ClockFrequency]);
}
