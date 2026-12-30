//! The ADC and the analog comparator of the ATtiny84A where they differ from
//! the ATmega2560's: chapters 15 and 16 of DS40002269A, at 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Drive;

use super::*;
use crate::asm::Asm;
use crate::attiny84a::{PART, device};
use crate::device::Model;
use crate::testing::build_for;

// The registers' addresses in data memory, chapter 22.
const DIDR0: u16 = 0x21;
const ADCSRB: u16 = 0x23;
const ADCL: u16 = 0x24;
const ADCH: u16 = 0x25;
const ADCSRA: u16 = 0x26;
const ADMUX: u16 = 0x27;
const ACSR: u16 = 0x28;
const PINA: u16 = 0x39;
const DDRA: u16 = 0x3A;
const PORTA: u16 = 0x3B;

/// ADMUX's REFS for VCC, AREF, 1.1 V and the reserved one (table 16-3).
const VCC_REF: u8 = 0b00 << 6;
const AREF: u8 = 0b01 << 6;
const VINT: u8 = 0b10 << 6;
const RESERVED: u8 = 0b11 << 6;

/// MUX5:0 for GND, the internal reference and the temperature sensor (table
/// 16-4).
const GND: u8 = 0b10_0000;
const INTERNAL: u8 = 0b10_0001;
const SENSOR: u8 = 0b10_0010;

const BIN: u8 = 1 << 7;
const ADLAR: u8 = 1 << 4;

/// ADPS for clocks of the ADC of 125 kHz.
const BY_64: u8 = 0b110;
/// The cycles of the chip's clock in one of the ADC's.
const ADC_CYCLE: u64 = 64;

/// ADCSRA for a conversion.
const START: u8 = ADEN | ADSC | BY_64;

/// An ATtiny84A at 8 MHz, with every parameter typical.
fn tiny() -> Board {
    Board::new(device()).unprogram("CKDIV8").skip_start_up().params(Param::Typical)
}

/// A chip of `board` that runs NOPs, at [`VCC`]. Its findings do not stop it.
fn idle(board: Board) -> Standalone {
    let mut mcu = build_for(board, |a: &mut Asm| {
        for _ in 0..1000 {
            a.nop();
        }
        a.rjmp(0);
    });
    mcu.volts_set(VCC);
    for kind in [
        FindingKind::ClockFrequency,
        FindingKind::SetupTime,
        FindingKind::FloatingInput,
        FindingKind::UndefinedRegister,
    ] {
        mcu.sim.allow(kind);
    }
    mcu
}

fn set(mcu: &mut Standalone, addr: u16, value: u8) {
    mcu.write(u32::from(addr), Size::Byte, u32::from(value)).unwrap();
}

fn get(mcu: &mut Standalone, addr: u16) -> u8 {
    mcu.read(u32::from(addr), Size::Byte).unwrap() as u8
}

fn run_for(mcu: &mut Standalone, cycles: u64) -> Result<(), Fault> {
    let end = mcu.cycles() + cycles;
    while mcu.cycles() < end {
        mcu.step()?;
    }
    Ok(())
}

/// The result in ADCH and ADCL.
fn result(mcu: &mut Standalone) -> u16 {
    u16::from(get(mcu, ADCL)) | u16::from(get(mcu, ADCH)) << 8
}

/// The result of a conversion with `admux` and `adcsrb`, the reference settled,
/// with the pins at `pins`.
fn converted(board: Board, admux: u8, adcsrb: u8, pins: &[(&str, f64)]) -> u16 {
    let mut mcu = idle(board);
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    set(&mut mcu, ADCSRB, adcsrb);
    set(&mut mcu, ADMUX, admux);
    set(&mut mcu, ADCSRA, ADEN | BY_64);
    run_for(&mut mcu, 8_100).unwrap();
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [], "{admux:#010b}");
    result(&mut mcu)
}

/// The fault of the ADC that a conversion stops the chip for.
fn refused(admux: u8, adcsrb: u8, pins: &[(&str, f64)]) -> Fault {
    let mut mcu = idle(tiny());
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    set(&mut mcu, ADCSRB, adcsrb);
    set(&mut mcu, ADMUX, admux);
    set(&mut mcu, ADCSRA, START);
    run_for(&mut mcu, 3_000).unwrap_err()
}

fn undefined_in_adc(what: &'static str) -> Fault {
    in_u1(PART, in_peripheral("ADC", PeripheralFault::Undefined { what }))
}

/// How many cycles of the ADC's clock a conversion takes that is asked for
/// now, from its start to [`SEEN_AFTER`] before the CPU sees it end.
fn takes(mcu: &mut Standalone) -> u64 {
    let cycle = mcu.cycles();
    set(mcu, ADCSRA, START | ADIF);
    let start = adc(mcu, |regs| regs.edge_from(cycle));
    (until_adif(mcu) - SEEN_AFTER - start) / ADC_CYCLE
}

/// Table 16-4: MUX5:0 0 to 7 are ADC0 to ADC7, on PA0 to PA7. Section 16.11.1:
/// the result is VIN · 1024 / VREF.
#[test]
fn each_channel_converts_its_own_pin() {
    let names: Vec<String> = (0..8).map(|n| format!("PA{n}")).collect();
    for channel in 0..8 {
        let volts = |n: u8| if n == channel { 1.25 } else { 3.75 };
        let pins: Vec<_> = (0..8).map(|n| (&names[usize::from(n)][..], volts(n))).collect();
        assert_eq!(converted(tiny(), VCC_REF | channel, 0, &pins), 256, "ADC{channel}");
    }
}

/// Table 16-4: 0 V and the internal reference of 1.1 V are channels of their
/// own. 1.1 V of 5 V is 225.28.
#[test]
fn gnd_and_the_internal_reference_are_channels() {
    assert_eq!(converted(tiny(), VCC_REF | GND, 0, &[]), 0);
    assert_eq!(converted(tiny(), VCC_REF | INTERNAL, 0, &[]), 225);
    assert_eq!(converted(tiny(), VINT | INTERNAL, 0, &[]), 0x3FF);
}

/// Table 16-3: REFS 00 is VCC, 01 AREF on PA0 and 10 the internal reference of
/// 1.1 V.
#[test]
fn refs_selects_vcc_aref_or_the_internal_reference() {
    let pins = [("PA0", 2.5), ("PA1", 0.5505)];
    for (refs, code) in [(VCC_REF, 112), (AREF, 225), (VINT, 512)] {
        assert_eq!(converted(tiny(), refs | 1, 0, &pins), code, "{refs:#010b}");
    }
}

/// Table 16-3: REFS 11 is reserved.
#[test]
fn the_reserved_reference_faults() {
    let fault = refused(RESERVED, 0, &[("PA0", 1.0)]);
    assert_eq!(fault, undefined_in_adc("a reserved reference of the ADC (REFS)"));
}

/// Table 10-6: with REFS 01, PUOE, DDOE and PVOE take PA0 from its port, and
/// with 11 too. An output or a pull-up lets AREF go.
#[test]
fn aref_takes_pa0_from_its_port() {
    for (ddr, driven) in [(1, Drive::High), (0, Drive::PullUp)] {
        let mut mcu = idle(tiny());
        set(&mut mcu, PORTA, 1);
        set(&mut mcu, DDRA, ddr);
        let pa0 = mcu.pad("PA0").unwrap();
        for (refs, level) in [
            (VCC_REF, Level::High),
            (AREF, Level::Floating),
            (VINT, Level::High),
            (RESERVED, Level::Floating),
        ] {
            set(&mut mcu, ADMUX, refs);
            run_for(&mut mcu, 4).unwrap();
            assert_eq!(mcu.nets().level(pa0), level, "{driven:?}, {refs:#010b}");
        }
    }
}

/// Table 10-6 has DIEOE and DIEOV of PA0 without REFS: PINA reads it as AREF.
#[test]
fn pina_reads_pa0_as_aref() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUX, AREF);
    hold(&mut mcu, "PA0", 4.5);
    run_for(&mut mcu, 4).unwrap();
    assert_eq!(get(&mut mcu, PINA) & 1, 1);
}

/// Section 16.13.1: when REFS changes, "the next conversion will take 25 ADC
/// clock cycles". Table 16-1: the others take 13.
///
/// Microchip's simulator core for the ATtiny84A has it take 13.
#[test]
fn the_conversion_after_a_change_of_refs_takes_25_cycles() {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PA0", 2.5);
    set(&mut mcu, ADMUX, VCC_REF | GND);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
    set(&mut mcu, ADMUX, AREF | GND);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
    set(&mut mcu, ADMUX, AREF | 1);
    hold(&mut mcu, "PA1", 1.0);
    assert_eq!(takes(&mut mcu), 13, "MUX5:0 alone");
}

/// Table 20-8: a differential free running conversion takes from 70 to 280 µs,
/// at 200 to 50 kHz, which is 14 cycles. Chapter 16 does not say why. The
/// ATmega2560 has it for CKADC2 (DS40002211A section 26.4.1), and so has
/// Microchip's simulator core for the ATtiny84A.
#[test]
fn a_differential_free_running_conversion_takes_14_cycles() {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PA0", 2.5);
    hold(&mut mcu, "PA1", 2.0);
    set(&mut mcu, ADMUX, VCC_REF | 0b00_1000);
    set(&mut mcu, ADCSRA, START | ADATE);
    let mut ends = Vec::new();
    for _ in 0..4 {
        ends.push(until_adif(&mut mcu));
        set(&mut mcu, ADCSRA, ADEN | ADATE | ADIF | BY_64);
    }
    let spans: Vec<u64> = ends.windows(2).map(|pair| pair[1] - pair[0]).collect();
    assert_eq!(spans, [14 * ADC_CYCLE; 3]);
}

/// Chapter 16 does not say when a differential conversion starts. Microchip's
/// simulator core for the ATtiny84A has CKADC2 rise as the ATmega2560's does,
/// two cycles of the ADC's clock apart from ADEN, and a write of ADSC up
/// to a cycle of the chip's clock after a rise still catches it. The first
/// conversion then takes 25 cycles from the next edge of the ADC's clock.
#[test]
fn a_differential_conversion_starts_after_a_rise_of_ckadc2() {
    let ends = |wait: u64| {
        let mut mcu = idle(tiny());
        hold(&mut mcu, "PA0", 2.5);
        hold(&mut mcu, "PA1", 2.0);
        set(&mut mcu, ADMUX, VCC_REF | 0b00_1000);
        set(&mut mcu, ADCSRA, ADEN | BY_64);
        run_for(&mut mcu, wait).unwrap();
        set(&mut mcu, ADCSRA, START);
        (until_adif(&mut mcu) - SEEN_AFTER - enabled_at(&mcu)) * 2 / ADC_CYCLE
    };
    // In half cycles of the ADC's clock: the rise, half a cycle to the edge,
    // and the conversion.
    let rise = 2 * ADC_CYCLE;
    assert_eq!([ends(1), ends(rise + 1)], [2 * 2 + 1 + 50; 2]);
    assert_eq!([ends(rise + 2), ends(2 * rise + 1)], [4 * 2 + 1 + 50; 2]);
}

/// Table 16-5: the inputs of each channel at a gain of 1, by MUX5:1. MUX0 has
/// 20.
const PAIRS: [(u8, u8, u8); 27] = [
    (0b100011, 0, 0),
    (0b001000, 0, 1),
    (0b001010, 0, 3),
    (0b101000, 1, 0),
    (0b001100, 1, 2),
    (0b001110, 1, 3),
    (0b101100, 2, 1),
    (0b010000, 2, 3),
    (0b101010, 3, 0),
    (0b101110, 3, 1),
    (0b110000, 3, 2),
    (0b100100, 3, 3),
    (0b010010, 3, 4),
    (0b010100, 3, 5),
    (0b010110, 3, 6),
    (0b011000, 3, 7),
    (0b110010, 4, 3),
    (0b011010, 4, 5),
    (0b110100, 5, 3),
    (0b111010, 5, 4),
    (0b011100, 5, 6),
    (0b110110, 6, 3),
    (0b111100, 6, 5),
    (0b011110, 6, 7),
    (0b111000, 7, 3),
    (0b111110, 7, 6),
    (0b100110, 7, 7),
];

/// Table 16-5, with BIN: each channel has its inputs, and a gain of 1 or 20.
/// Section 16.11.3: the result is (VPOS - VNEG) · GAIN · 512 / VREF, in two's
/// complement.
#[test]
fn each_differential_channel_has_its_inputs_and_gain() {
    // No two pairs have the same difference.
    let volts = |n: u8| 2.0 + f64::from(1 << n) / 1000.0;
    let names: Vec<String> = (0..8).map(|n| format!("PA{n}")).collect();
    let pins: Vec<_> = (0..8).map(|n| (&names[usize::from(n)][..], volts(n))).collect();
    let expected = |positive: u8, negative: u8, gain: f64| {
        let code = (volts(positive) - volts(negative)) * gain * 512.0 / VCC;
        code.floor() as i16 as u16 & 0x3FF
    };
    for (mux, positive, negative) in PAIRS {
        let code = converted(tiny(), VCC_REF | mux, BIN, &pins);
        assert_eq!(code, expected(positive, negative, 1.0), "{mux:#08b}");
        if mux != 0b100011 {
            let code = converted(tiny(), VCC_REF | mux | 1, BIN, &pins);
            assert_eq!(code, expected(positive, negative, 20.0), "{:#08b}", mux | 1);
        }
    }
}

/// Section 16.11.3: from -512 to 511.
#[test]
fn a_bipolar_result_ends_at_the_reference() {
    for (pa1, code) in [(0.0, 0x1FF), (4.0, 0x200)] {
        let pins = [("PA0", 2.0), ("PA1", pa1)];
        assert_eq!(converted(tiny(), VCC_REF | 0b00_1001, BIN, &pins), code);
    }
}

/// Section 16.11.2: without BIN the result is (VPOS - VNEG) · GAIN · 1024 /
/// VREF, from 0 to 1023.
#[test]
fn a_unipolar_differential_result_is_in_1024ths_of_the_reference() {
    for (pa0, mux, code) in
        [(3.25, 0b00_1000, 256), (2.0625, 0b00_1001, 256), (3.0, 0b00_1001, 1023), (2.0, 8, 0)]
    {
        let pins = [("PA0", pa0), ("PA1", 2.0)];
        assert_eq!(converted(tiny(), VCC_REF | mux, 0, &pins), code, "{pa0} V, {mux:#08b}");
    }
}

/// A negative difference in the unipolar mode is "saturated to zero" by section
/// 16.11.2, and "saturated to the voltage reference" by section 16.13.4.
#[test]
fn a_negative_difference_without_bin_faults() {
    let what = "a differential ADC conversion of a negative voltage in unipolar mode (ADCSRB BIN)";
    let fault = refused(VCC_REF | 0b00_1000, 0, &[("PA0", 1.0), ("PA1", 2.0)]);
    assert_eq!(fault, undefined_in_adc(what));
}

/// Section 16.13.4: BIN is of the gain stage, which single ended channels
/// bypass (section 16.3).
#[test]
fn bin_does_not_change_a_single_ended_result() {
    assert_eq!(converted(tiny(), VCC_REF, BIN, &[("PA0", 3.75)]), 768);
}

/// Table 16-2: 230 LSB at -40 °C, 300 at 25 °C and 370 at 85 °C, against 1.1 V
/// (section 16.12).
#[test]
fn the_temperature_sensor_reads_as_the_typical_case() {
    for (celsius, code) in [(-40.0, 230), (25.0, 300), (85.0, 370)] {
        let board = tiny().temperature(celsius);
        assert_eq!(converted(board, VINT | SENSOR, 0, &[]), code, "{celsius} °C");
    }
}

/// Section 16.12: "The internal 1.1V reference must also be selected".
#[test]
fn the_temperature_sensor_without_the_internal_reference_faults() {
    let what = "the ADC's temperature sensor without the 1.1 V reference (REFS)";
    assert_eq!(refused(VCC_REF | SENSOR, 0, &[]), undefined_in_adc(what));
}

/// Table 16-4, note 2: "After switching to internal voltage reference the ADC
/// requires a settling time of 1ms before measurements are stable. [...] The
/// ADC must be enabled during the settling time."
#[test]
fn a_conversion_within_1_ms_of_selecting_the_internal_reference_is_a_finding() {
    for (admux, wait, findings) in [
        (VINT | GND, 7_900, vec![FindingKind::SetupTime]),
        (VINT | GND, 8_000, vec![]),
        (VCC_REF | INTERNAL, 7_900, vec![FindingKind::SetupTime]),
        (VCC_REF | INTERNAL, 8_000, vec![]),
        (VCC_REF | GND, 0, vec![]),
    ] {
        let mut mcu = idle(tiny());
        // The ADC is off for a while with it selected, which does not count.
        set(&mut mcu, ADMUX, admux);
        run_for(&mut mcu, 4_000).unwrap();
        set(&mut mcu, ADCSRA, ADEN | BY_64);
        run_for(&mut mcu, wait).unwrap();
        set(&mut mcu, ADCSRA, START);
        until_adif(&mut mcu);
        assert_eq!(kinds(&mcu), findings, "{admux:#010b} after {wait}");
    }
}

/// Section 16.13.4: ADLAR is in ADCSRB, and left adjusts the result at once.
#[test]
fn adlar_in_adcsrb_left_adjusts_the_result() {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PA0", 3.76);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(result(&mut mcu), 770);
    set(&mut mcu, ADCSRB, ADLAR);
    assert_eq!(result(&mut mcu), 770 << 6);
}

/// Sections 16.13.1 and 16.13.4: all bits of ADMUX and ADCSRB are R/W, the
/// reserved bit 3 of ADCSRB "will always read as what was wrote there". Section
/// 15.2.2 has bits 5 and 3 as read-only, but Microchip's simulator core for the
/// ATtiny84A reads both as written.
#[test]
fn admux_and_adcsrb_read_as_written() {
    let mut mcu = idle(tiny());
    for register in [ADMUX, ADCSRB] {
        for value in [0xFF, 0x00] {
            set(&mut mcu, register, value);
            assert_eq!(get(&mut mcu, register), value);
        }
    }
}

/// Section 16.13.5: DIDR0 disables the digital inputs of PA0 to PA7, whose bits
/// of PINA read as zero.
#[test]
fn didr0_disables_the_digital_inputs_of_port_a() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PORTA, 0xFF);
    run_for(&mut mcu, 4).unwrap();
    for bit in 0..8 {
        set(&mut mcu, DIDR0, 1 << bit);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!(get(&mut mcu, PINA), !(1 << bit));
        assert_eq!(get(&mut mcu, DIDR0), 1 << bit);
    }
}

/// Table 16-7: Timer/Counter0's compare match A, ADTS 011, starts a conversion.
#[test]
fn timer_counter0_triggers_conversions() {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PA0", 1.25);
    set(&mut mcu, ADCSRB, 0b011);
    set(&mut mcu, ADCSRA, ADEN | ADATE | BY_64);
    run_for(&mut mcu, 4_000).unwrap();
    assert!(!adc(&mcu, |regs| regs.adif));
    // OCR0A, and TCCR0B.
    set(&mut mcu, 0x56, 0x10);
    set(&mut mcu, 0x53, 1);
    until_adif(&mut mcu);
    assert_eq!(result(&mut mcu), 256);
}

// ---- the analog comparator ----

/// ACO as ACSR reads it, with the registers and the pins as given, and the
/// kinds of the findings.
fn aco(
    acsr: u8,
    [adcsra, admux, adcsrb]: [u8; 3],
    pins: &[(&str, f64)],
) -> (bool, Vec<FindingKind>) {
    let mut mcu = idle(tiny());
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    for (addr, value) in [(ADCSRA, adcsra), (ADMUX, admux), (ADCSRB, adcsrb), (ACSR, acsr)] {
        set(&mut mcu, addr, value);
    }
    run_for(&mut mcu, 1_000).unwrap();
    (get(&mut mcu, ACSR) & ACO != 0, kinds(&mcu))
}

/// Section 15: ACO is set while AIN0, PA1, is above AIN1, PA2 (table 10-5 and
/// 10-6).
#[test]
fn the_comparator_compares_pa1_with_pa2() {
    for (volts, high) in [(2.0, true), (3.0, false)] {
        let pins = [("PA1", 2.5), ("PA2", volts)];
        assert_eq!(aco(0, [0; 3], &pins), (high, vec![]), "{volts} V");
    }
}

/// Section 15.2.1: ACBG has the bandgap reference, of 1.1 V, in place of AIN0.
#[test]
fn acbg_compares_the_bandgap_with_ain1() {
    for (volts, high) in [(1.0, true), (1.2, false)] {
        assert_eq!(aco(ACBG, [0; 3], &[("PA2", volts)]), (high, vec![]), "{volts} V");
    }
}

/// Table 15-1: with ACME set and ADEN clear, MUX2:0 select ADC0 to ADC7 for the
/// negative input. Otherwise it is AIN1.
#[test]
fn acme_has_the_adcs_multiplexer_select_the_negative_input() {
    for channel in [0u8, 2, 3, 4, 5, 6, 7] {
        let pin = format!("PA{channel}");
        for (volts, high) in [(2.0, true), (3.0, false)] {
            let mut pins = vec![("PA1", 2.5), (&pin[..], volts)];
            if channel != 2 {
                pins.push(("PA2", 5.0 - volts));
            }
            assert_eq!(aco(0, [0, channel, ACME], &pins), (high, vec![]), "ADC{channel}");
            if channel != 2 {
                let enabled = [ADEN | BY_64, channel, ACME];
                assert_eq!(aco(0, enabled, &pins), (!high, vec![]), "ADC{channel}, ADEN");
            }
        }
    }
}

/// Table 15-1 has no negative input for the other channels, so that nobody
/// knows ACO.
#[test]
fn acme_with_a_channel_that_is_no_pin_is_a_finding() {
    let pins = [("PA0", 1.0), ("PA1", 2.5), ("PA2", 3.0)];
    for channel in [0b00_1000, GND] {
        let (_, kinds) = aco(0, [0, channel, ACME], &pins);
        assert_eq!(kinds, [FindingKind::UndefinedRegister], "{channel:#08b}");
    }
}

/// Table 9-1: ANA_COMP is at 0x000C, and ADC at 0x000D.
#[test]
fn the_comparator_and_the_adc_have_their_vectors() {
    let vectors = device().models.iter().find_map(|planned| match planned.model {
        Model::Adc { vector, comparator, .. } => Some((comparator, vector)),
        _ => None,
    });
    assert_eq!(vectors, Some((0x000C, 0x000D)));
}
