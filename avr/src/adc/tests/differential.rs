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

/// Section 26.4.1: a differential conversion "initiated by the user when
/// CKADC2 is high will take 14 ADC clock cycles", and 13 when it is low. The
/// datasheet does not say which phase CKADC2 has at which edge, so a
/// conversion but the first since ADEN, which takes 25 by table 26-1, faults.
#[test]
fn a_second_differential_conversion_since_aden_faults() {
    let mut mcu = chip(board(), LOCK, ADEN | ADSC | BY_128, AVCC | 0b1_0000, 0);
    hold(&mut mcu, "PF0", 2.0);
    hold(&mut mcu, "PF1", 1.0);
    let what = "a differential conversion of the ADC but the first since ADEN, whose length \
                depends on the phase of CKADC2 (MUX5:0)";
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Unmodelled { what }));
}

/// Table 26-6, note: "Free running mode cannot be used for differential
/// channels".
#[test]
fn free_running_mode_with_a_differential_channel_faults() {
    let mut mcu = chip(board(), RUN, ADEN | ADSC | ADATE | BY_128, AVCC | 0b1_0000, 0);
    hold(&mut mcu, "PF0", 2.0);
    hold(&mut mcu, "PF1", 1.0);
    let what = "free running mode with a differential channel of the ADC (ADTS)";
    assert_eq!(fault_of(mcu), in_adc(PeripheralFault::Undefined { what }));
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
