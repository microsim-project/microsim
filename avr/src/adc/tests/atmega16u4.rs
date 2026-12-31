//! The ADC and the analog comparator of the ATmega32U4 where they differ from
//! the ATmega2560's: chapters 23 and 24 of Atmel-7766J.

use microsim_core::ComponentFault;
use microsim_core::param::Param;

use super::triggers::{follow, prescaler_from, set, triggers_within};
use super::*;
use crate::atmega32u4;
use crate::testing::build_for;
use crate::timer10::{OCR4A, OCR4B, OCR4D, TC4H, TCCR4B, TIFR4};

/// ADMUX's REFS for a reserved reference and for 2.56 V (table 24-3).
const RESERVED: u8 = 0b10 << 6;
const VINT: u8 = 0b11 << 6;

/// ADCSRB's ADHSM and MUX5 (section 24.9.4).
const ADHSM: u8 = 1 << 7;
const MUX5: u8 = 1 << 5;

/// ADCSRA for a conversion at 125 kHz.
const START: u8 = ADEN | ADSC | BY_128;

/// The channels that are pins, with MUX5:0 (table 24-4) and the pin (tables
/// 10-3, 10-8 and 10-13).
const PINS: [(u8, u8, &str); 12] = [
    (0, 0b00_0000, "PF0"),
    (1, 0b00_0001, "PF1"),
    (4, 0b00_0100, "PF4"),
    (5, 0b00_0101, "PF5"),
    (6, 0b00_0110, "PF6"),
    (7, 0b00_0111, "PF7"),
    (8, 0b10_0000, "PD4"),
    (9, 0b10_0001, "PD6"),
    (10, 0b10_0010, "PD7"),
    (11, 0b10_0011, "PB4"),
    (12, 0b10_0100, "PB5"),
    (13, 0b10_0101, "PB6"),
];

/// An ATmega32U4 on a 16 MHz crystal, with every parameter typical and port F
/// the firmware's.
fn mega32u4() -> Board {
    Board::new(atmega32u4::device())
        .crystal(16_000_000)
        .unprogram("CKDIV8")
        .unprogram("JTAGEN")
        .unprogram("HWBE")
        .skip_start_up()
        .params(Param::Typical)
}

/// The brown-out detector on, as the chip is shipped (table 28-3), which keeps
/// the bandgap reference on.
fn with_bod() -> Board {
    mega32u4().fuse("BODLEVEL", 0b011)
}

/// The brown-out detector off (table 8-1).
fn without_bod() -> Board {
    mega32u4().fuse("BODLEVEL", 0b111)
}

/// A chip that has [`RUN`]'s NOPs before it, so that the tests write the
/// registers.
fn running() -> Standalone {
    let mut mcu = chip(mega32u4(), RUN, 0, 0, 0);
    step_to(&mut mcu, RUN, "written");
    mcu
}

/// ADMUX and ADCSRB for `mux`, MUX5:0, with `refs`.
fn selecting(refs: u8, mux: u8) -> (u8, u8) {
    (refs | mux & MUX, if mux & 0x20 != 0 { MUX5 } else { 0 })
}

/// The result of a conversion of `mux`, MUX5:0, with `refs`, and with `pins` at
/// their volts.
fn converted(refs: u8, mux: u8, pins: &[(&str, f64)]) -> u16 {
    let (admux, adcsrb) = selecting(refs, mux);
    let mut mcu = chip(mega32u4(), CONVERT, START, admux, adcsrb);
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    step_to(&mut mcu, CONVERT, "read");
    read(&mcu)
}

/// The fault of the ADC that `mcu` stops for.
fn refused(mcu: Standalone) -> PeripheralFault {
    match fault_of(mcu) {
        Fault::Component { fault: ComponentFault::Peripheral { fault, .. }, .. } => fault,
        fault => panic!("{fault}"),
    }
}

// ---- channels ----

/// Table 24-4: MUX5:0 select ADC0, ADC1 and ADC4 to ADC13.
#[test]
fn each_channel_converts_its_own_pin() {
    for (channel, mux, _) in PINS {
        let volts = |&(other, _, pin): &(u8, u8, &'static str)| {
            (pin, if other == channel { 2.5 } else { 1.0 })
        };
        let pins: Vec<_> = PINS.iter().map(volts).collect();
        assert_eq!(converted(AVCC, mux, &pins), 512, "ADC{channel}");
    }
}

/// Table 24-4: MUX5:0 at 011110 converts the bandgap reference, VBG of table
/// 8-3, and at 011111 GND.
#[test]
fn the_bandgap_and_gnd_are_channels_of_their_own() {
    assert_eq!(converted(AVCC, 0b01_1110, &[]), 225);
    assert_eq!(converted(AVCC, 0b01_1111, &[]), 0);
}

/// Table 24-4, every differential channel: MUX5:0, the positive input, the
/// negative input and the gain. The table has the others as N/A, but for the
/// temperature sensor, and they fault.
#[test]
fn each_differential_channel_has_its_inputs_and_gain() {
    let mut table: Vec<(u8, usize, usize, f64)> = vec![
        (0b00_1001, 1, 0, 10.0),
        (0b00_1011, 1, 0, 200.0),
        (0b01_0000, 0, 1, 1.0),
        (0b10_0110, 1, 0, 40.0),
    ];
    for (first, negative, gain) in [
        (0b01_0100, 1, 1.0),
        (0b10_1000, 0, 10.0),
        (0b10_1100, 1, 10.0),
        (0b11_0000, 0, 40.0),
        (0b11_0100, 1, 40.0),
        (0b11_1000, 0, 200.0),
        (0b11_1100, 1, 200.0),
    ] {
        table.extend((0..4).map(|i| (first + i, usize::from(4 + i), negative, gain)));
    }
    let sensor = 0b10_0111;
    let single = PINS.map(|(_, mux, _)| mux);
    let mut mcu = running();
    for mux in 0..64u8 {
        let (admux, adcsrb) = selecting(AVCC, mux);
        set(&mut mcu, ADMUX, admux);
        set(&mut mcu, ADCSRB, adcsrb);
        let input = adc(&mcu, Regs::input);
        if let Some(&(_, positive, negative, gain)) = table.iter().find(|row| row.0 == mux) {
            assert_eq!(input, Ok(Input::Differential { positive, negative, gain }), "{mux:#08b}");
        } else if single.contains(&mux) || matches!(mux, BANDGAP | GROUND) {
            assert!(input.is_ok(), "{mux:#08b}");
        } else if mux != sensor {
            let what = "an ADC conversion of a reserved channel (MUX5:0)";
            assert_eq!(input, Err(PeripheralFault::Undefined { what }), "{mux:#08b}");
        }
    }
}

/// Section 24.6: a temperature sensor is on MUX5:0 100111. The datasheet does
/// not say what voltage it has at which temperature.
#[test]
fn a_conversion_of_the_temperature_sensor_faults() {
    let (admux, adcsrb) = selecting(VINT, 0b10_0111);
    let mcu = chip(mega32u4().temperature(25.0), RUN, START, admux, adcsrb);
    let what =
        "the ATmega32U4's temperature sensor, whose voltage its datasheet does not give (MUX5:0)";
    assert_eq!(refused(mcu), PeripheralFault::Unmodelled { what });
}

// ---- results ----

/// Table 24-3: REFS 11 is the internal reference of 2.56 V, VINT of table 29-7,
/// from 2.4 V to 2.8 V. 10 is reserved.
#[test]
fn refs_11_is_the_reference_of_2v56() {
    assert_eq!(converted(VINT, 0, &[("PF0", 1.281)]), 512);
    let low = mega32u4().param("VINT", Param::Minimum).unwrap();
    let mut mcu = chip(low, CONVERT, START, VINT, 0);
    hold(&mut mcu, "PF0", 1.201);
    step_to(&mut mcu, CONVERT, "read");
    assert_eq!(read(&mcu), 512);
    let what = "a reserved reference of the ADC (REFS)";
    let mcu = chip(mega32u4(), RUN, START, RESERVED, 0);
    assert_eq!(refused(mcu), PeripheralFault::Undefined { what });
}

/// Section 24.8 has a result as VIN · 1023 / VREF, but 0x3FF as "the selected
/// reference voltage minus one LSB", which takes 1024, as section 24.7.4's "2^n
/// steps" do. The model has 1024, as DS40002211A section 26.7 does: 2.5 V of
/// 5 V is 512, where 1023 would have 511.
#[test]
fn a_result_is_the_input_in_1024ths_of_the_reference() {
    for (volts, expected) in [(0.0, 0), (1.0, 204), (2.5, 512), (4.99, 1021), (5.0, 1023)] {
        assert_eq!(converted(AVCC, 0, &[("PF0", volts)]), expected, "{volts} V");
    }
}

/// Section 24.8, example 1: ADMUX 0xE9 is ADC1 - ADC0 times 10, against 2.56 V
/// and left adjusted. With ADC1 at 300 mV and ADC0 at 500 mV the result is
/// -400, so that ADCL reads 0x00 and ADCH 0x9C.
///
/// Example 2, ADMUX 0xF0, has ADC0 - ADC1 at the same voltages as -41, which it
/// writes as 0x029, without its sign. Table 24-2 has negative results in two's
/// complement, and 512 · -200 / 2560 is -40, 0x3D8.
#[test]
fn a_differential_result_is_as_the_datasheets_example() {
    let example = |admux: u8, adc0, adc1| {
        converted(admux & !MUX, admux & MUX, &[("PF0", adc0), ("PF1", adc1)])
    };
    // A hundredth of a step above the example, so that no rounding decides.
    assert_eq!(example(0xE9, 0.5, 0.300_005), 0x9C00);
    assert_eq!(example(0xF0, 0.300_05, 0.5), 0x3D8 << 6);
}

// ---- ADCSRB ----

/// Section 24.9.4: ADHSM, ACME, MUX5 and ADTS3:0 read as written. Its table has
/// MUX5 and ADTS3 as read-only, but the text has firmware select with them, and
/// section 23.1.1 has MUX5 as writable. Bit 4 is reserved and reads as zero.
#[test]
fn adcsrb_reads_as_written_but_for_its_reserved_bit() {
    let mut mcu = running();
    assert_eq!(mcu.read(ADCSRB.into(), Size::Byte), Ok(0));
    set(&mut mcu, ADCSRB, 0xFF);
    assert_eq!(mcu.read(ADCSRB.into(), Size::Byte), Ok(0b1110_1111));
}

/// Section 24.4: "setting the ADHSM bit in ADCSRB allows an increased ADC clock
/// frequency". Without it a clock above the 1 MHz of the ATmega2560's
/// DS40002211A table 31-9 is a finding, as Atmel-7766J gives no limit of its
/// own.
#[test]
fn adhsm_allows_a_faster_clock() {
    for (adcsrb, adps, expected) in
        [(0, BY_16, vec![]), (0, BY_4, vec![FindingKind::ClockFrequency]), (ADHSM, BY_4, vec![])]
    {
        let mut mcu = chip(mega32u4(), CONVERT, ADEN | ADSC | adps, AVCC, adcsrb);
        hold(&mut mcu, "PF0", 1.0);
        step_to(&mut mcu, CONVERT, "read");
        assert_eq!((read(&mcu), kinds(&mcu)), (204, expected), "{adcsrb:#x} {adps}");
    }
}

/// Section 24.4 and table 24-1: the first conversion takes 25 cycles of the
/// ADC's clock.
#[test]
fn the_first_conversion_takes_25_cycles_of_the_adcs_clock() {
    let mut mcu = chip(mega32u4(), RUN, START, AVCC | GND, 0);
    let adif = until_adif(&mut mcu);
    assert_eq!(adif - enabled_at(&mcu), 64 + 25 * 128 + SEEN_AFTER);
}

/// Section 24.4 has the first conversion sample its input 13.5 cycles after it
/// starts, and table 24-1 at 14.5. The model takes the text's, which is the
/// ATmega2560's too (DS40002211A table 26-1).
#[test]
fn the_first_conversion_samples_13_5_cycles_after_it_starts() {
    for (after, expected) in [(false, 512), (true, 204)] {
        let mut mcu = chip(mega32u4(), RUN, START, AVCC, 0);
        let adc0 = hold(&mut mcu, "PF0", 1.0);
        step_to(&mut mcu, RUN, "written");
        let sampled = enabled_at(&mcu) + 64 + 27 * 64;
        let at = if after { sampled + 2 } else { sampled - 2 };
        while mcu.cycles() < at {
            mcu.step().unwrap();
        }
        mcu.sim.source_set(adc0, 2.5);
        until_adif(&mut mcu);
        assert_eq!(adc(&mcu, |regs| regs.result), Some(expected), "after: {after}");
    }
}

// ---- auto triggers ----

/// Table 24-6: ADTS 8 to 11 are Timer/Counter4's overflow and its compare
/// matches A, B and D. A flag is set by the count that leaves the match
/// (section 15.4), and TOV4 by the one from OCR4C, 0xFF after reset, to 0.
#[test]
fn timer_counter4_triggers_conversions() {
    for (adts, count) in [(8, 256), (9, 0x11), (10, 0x21), (11, 0x31)] {
        let mut mcu = follow(running(), adts, BY_16);
        for (ocr, value) in [(OCR4A, 0x10), (OCR4B, 0x20), (OCR4D, 0x30)] {
            set(&mut mcu, TC4H, 0);
            set(&mut mcu, ocr, value);
        }
        assert!(!triggers_within(&mut mcu, 1000), "ADTS {adts}: before its flag rises");
        let started = mcu.cycles();
        set(&mut mcu, TCCR4B, 1);
        assert!(triggers_within(&mut mcu, 1000), "ADTS {adts}");
        assert_eq!(prescaler_from(&mcu) - started, count, "ADTS {adts}");
        until_adif(&mut mcu);
        // The flag stays set, and is no other edge until it is cleared.
        assert!(!triggers_within(&mut mcu, 1000), "ADTS {adts}: its flag still set");
        set(&mut mcu, TIFR4, 0xFF);
        assert!(triggers_within(&mut mcu, 300), "ADTS {adts}: its flag cleared");
    }
}

/// Table 24-6: the sources that the ATmega2560 has too are the same with
/// ADTS3 clear. Timer/Counter0's overflow is 4.
#[test]
fn timer_counter0_triggers_conversions() {
    let mut mcu = follow(running(), 4, BY_16);
    assert!(!triggers_within(&mut mcu, 1000));
    set(&mut mcu, 0x45, 1); // TCCR0B
    assert!(triggers_within(&mut mcu, 300));
}

/// Table 24-6 has no sources for ADTS 12 to 15. Section 24.9.4: "If ADATE is
/// cleared, the ADTS3:0 settings will have no effect."
#[test]
fn a_trigger_source_that_the_table_leaves_out_faults_with_adate() {
    for adts in 12..16 {
        let mut mcu = chip(mega32u4(), CONVERT, START, AVCC, adts);
        hold(&mut mcu, "PF0", 1.0);
        step_to(&mut mcu, CONVERT, "read");
        assert_eq!(read(&mcu), 204);
        let what = "a reserved auto trigger source of the ADC (ADTS)";
        let mcu = chip(mega32u4(), RUN, ADEN | ADATE | BY_128, AVCC, adts);
        assert_eq!(refused(mcu), PeripheralFault::Undefined { what }, "ADTS {adts}");
    }
}

// ---- the interrupts ----

/// Table 9-1: ADC is vector 30 and ANALOG COMP vector 29, counted from 1.
/// Section 24.7: entering ADC noise reduction mode starts a conversion, whose
/// interrupt wakes the chip.
#[test]
fn a_conversion_in_adc_noise_reduction_mode_wakes_the_chip() {
    let mut mcu = build_for(mega32u4(), |a| {
        a.ldi(16, AVCC).sts(ADMUX, 16);
        a.ldi(16, ADEN | ADIE | BY_128).sts(ADCSRA, 16);
        a.ldi(16, NOISE_REDUCTION).out(0x33, 16); // SMCR
        a.sei().sleep().halt();
        while a.here() < 29 * 2 {
            a.nop();
        }
        a.lds(24, ADCL).lds(25, ADCH).ldi(20, 1).reti();
    });
    mcu.volts_set(VCC);
    hold(&mut mcu, "PF0", 2.5);
    mcu.advance_to(Time::from_us(300)).unwrap();
    assert_eq!((mcu.cpu.r[20], read(&mcu)), (1, 512));
}

// ---- the analog comparator ----

/// Whether ACO is set as the program reads ACSR after writing `acsr`, with the
/// registers and the pins as given, and the kinds of the findings.
fn aco(
    board: Board,
    acsr: u8,
    [adcsra, admux, adcsrb]: [u8; 3],
    pins: &[(&str, f64)],
) -> (bool, Vec<FindingKind>) {
    let mut mcu = chip(board, COMPARE, adcsra, admux, adcsrb);
    mcu.cpu.r[19] = acsr;
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    step_to(&mut mcu, COMPARE, "compared");
    (mcu.cpu.r[24] & ACO != 0, kinds(&mcu))
}

/// Table 23-2: without ACME, or with ADEN, the bandgap reference is on the
/// negative input. There is no AIN1. AIN0 is PE6 (table 10-11).
#[test]
fn the_comparator_compares_ain0_with_the_bandgap() {
    for (adcsra, adcsrb) in [(0, 0), (ADEN | BY_128, 0), (ADEN | BY_128, ACME)] {
        for (volts, high) in [(1.0, false), (1.2, true)] {
            // ADC0 would have it the other way round.
            let pins = [("PE6", volts), ("PF0", 2.2 - volts + 0.5)];
            let result = aco(with_bod(), 0, [adcsra, 0, adcsrb], &pins);
            assert_eq!(result, (high, vec![]), "{adcsra:#x} {adcsrb:#x} {volts} V");
        }
    }
}

/// Table 23-2: with ACME set and ADEN clear MUX2:0 select the negative input
/// from ADC0, ADC1 and ADC4 to ADC7.
#[test]
fn acme_has_the_adcs_multiplexer_select_the_negative_input() {
    for (channel, _, _) in &PINS[..6] {
        for (volts, high) in [(1.5, true), (2.5, false)] {
            let mut pins = vec![("PE6", 2.0)];
            let others = PINS
                .iter()
                .map(|&(other, _, pin)| (pin, if other == *channel { volts } else { 4.0 - volts }));
            pins.extend(others);
            let result = aco(mega32u4(), 0, [0, *channel, ACME], &pins);
            assert_eq!(result, (high, vec![]), "ADC{channel} at {volts} V");
        }
    }
}

/// Section 23.1.2: "When this bit is set, a fixed bandgap reference voltage
/// replaces the positive input to the Analog Comparator."
#[test]
fn acbg_compares_the_bandgap_with_a_channel() {
    for (volts, high) in [(1.0, true), (1.2, false)] {
        let pins = [("PF1", volts), ("PE6", 2.2 - volts)];
        assert_eq!(aco(with_bod(), ACBG, [0, 1, ACME], &pins), (high, vec![]), "{volts} V");
    }
}

/// Table 23-2 has MUX2:0 at 010 and 011 as N/A, and does not say what MUX5
/// does, where section 23.2 has "any of the ADC13..0 pins" as an input. With
/// ACBG and without ACME the bandgap reference is on both inputs. Reading ACSR
/// is a finding then, as nobody knows ACO.
#[test]
fn reading_aco_without_two_known_inputs_is_a_finding() {
    let pins = [("PE6", 2.0), ("PF0", 1.0), ("PD4", 1.0)];
    for (acsr, registers) in
        [(0, [0, 2, ACME]), (0, [0, 3, ACME]), (0, [0, 0, ACME | MUX5]), (ACBG, [0, 0, 0])]
    {
        let (_, kinds) = aco(with_bod(), acsr, registers, &pins);
        assert_eq!(kinds, [FindingKind::UndefinedRegister], "{acsr:#x} {registers:?}");
        let (_, kinds) = aco(with_bod(), acsr | ACD, registers, &pins);
        assert_eq!(kinds, [], "switched off");
    }
}

/// Section 8.8.1: the bandgap reference is on with the brown-out detector, with
/// ACBG and with the ADC enabled, and "the user must always allow the reference
/// to start up". Having it on the negative input is not in the list, so that
/// ACO is not known without one of these.
#[test]
fn reading_aco_with_the_bandgap_off_is_a_finding() {
    let ain0 = [("PE6", 2.0)];
    let (_, kinds) = aco(without_bod(), 0, [0; 3], &ain0);
    assert_eq!(kinds, [FindingKind::UndefinedRegister]);
    let (_, kinds) = aco(without_bod(), 0, [ADEN | BY_128, 0, 0], &ain0);
    assert_eq!(kinds, [FindingKind::SetupTime], "within tBG of ADEN");
    // Firmware may read ACSR to set ACD, with nothing on AIN0.
    let (_, kinds) = aco(without_bod(), 0, [0; 3], &[]);
    assert_eq!(kinds, []);
}

/// Table 23-2 and section 23.1.2: a comparison with the bandgap reference sets
/// ACI too, after tACID and the synchroniser. 500 ns are 8 cycles.
#[test]
fn aco_follows_a_crossing_of_the_bandgap_on_ain0() {
    let mut mcu = chip(with_bod(), COMPARE, 0, 0, 0);
    let ain0 = hold(&mut mcu, "PE6", 1.0);
    step_to(&mut mcu, COMPARE, "compared");
    mcu.sim.source_set(ain0, 1.2);
    let aco = changes(&mut mcu, ACO, 100).unwrap();
    assert!((9..=10).contains(&aco), "{aco} cycles");
    assert_eq!(changes(&mut mcu, ACI, 100), Some(1));
}

/// Section 7.9.2, PRADC: "The analog comparator cannot use the ADC input MUX
/// when the ADC is shut down."
#[test]
fn pradc_with_acme_set_faults() {
    let mut mcu = running();
    set(&mut mcu, ADCSRB, ACME);
    set(&mut mcu, 0x64, 1); // PRR0
    let what = "shutting the ADC down with its multiplexer on the comparator (ACME, ACNMUX)";
    let fault = in_peripheral("ADC", PeripheralFault::Undefined { what });
    assert_eq!(fault_of(mcu), in_u1("ATmega32U4-AU", fault));
}

// ---- the digital inputs ----

/// Sections 23.2.1, 24.9.5 and 24.9.6: DIDR0 disables the inputs of ADC0, ADC1
/// and ADC4 to ADC7, DIDR1 that of AIN0, and DIDR2 those of ADC8 to ADC13. "The
/// corresponding PIN Register bit will always read as zero when this bit is
/// set." The tables have R/W for the bits that no pin has too. The model has
/// these read as zero.
#[test]
fn didr_disables_the_digital_inputs() {
    let mut mcu = running();
    // PINB, PIND, PINE and PINF.
    let pins = |mcu: &mut Standalone| {
        [0x23, 0x29, 0x2C, 0x2F].map(|pin: u32| mcu.read(pin, Size::Byte).unwrap())
    };
    for (_, _, pin) in PINS {
        hold(&mut mcu, pin, VCC);
    }
    hold(&mut mcu, "PE6", VCC);
    let step = |mcu: &mut Standalone| (0..4).for_each(|_| mcu.step().unwrap());
    step(&mut mcu);
    let masked = |[b, d, e, f]: [u32; 4]| [b & 0x70, d & 0xD0, e & 0x40, f & 0xF3];
    assert_eq!(masked(pins(&mut mcu)), [0x70, 0xD0, 0x40, 0xF3]);
    for (didr, reads, expected) in [
        (DIDR0, 0xF3, [0x70, 0xD0, 0x40, 0]),
        (DIDR1, 0x01, [0x70, 0xD0, 0, 0xF3]),
        (DIDR2, 0x3F, [0, 0, 0x40, 0xF3]),
    ] {
        set(&mut mcu, didr, 0xFF);
        step(&mut mcu);
        assert_eq!(mcu.read(didr.into(), Size::Byte), Ok(reads), "{didr:#x}");
        assert_eq!(masked(pins(&mut mcu)), expected, "{didr:#x}");
        set(&mut mcu, didr, 0);
        step(&mut mcu);
    }
}
