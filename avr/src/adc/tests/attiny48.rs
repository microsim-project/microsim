//! The ADC of the ATtiny88 where it differs from the ATmega328P's: chapter 17
//! of doc8008H, at 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;

use super::*;
use crate::asm::Asm;
use crate::attiny88::{PART, device};
use crate::testing::build_for;

/// ADMUX's REFS0, bit 6 (table 17-3).
const INTERNAL: u8 = 0;
const VCC_REF: u8 = 1 << 6;

/// MUX3:0 for the temperature sensor, the bandgap reference and GND (table
/// 17-4).
const SENSOR: u8 = 0b1000;
const VBG: u8 = 0b1110;
const GND: u8 = 0b1111;

/// ADPS for clocks of the ADC of 125 kHz, and ADCSRA for a conversion.
const BY_64: u8 = 0b110;
const START: u8 = ADEN | ADSC | BY_64;

/// The pins of ADC0 to ADC7 (tables 10-3 and 10-8).
const PINS: [&str; 8] = ["PC0", "PC1", "PC2", "PC3", "PC4", "PC5", "PA0", "PA1"];

/// An ATtiny88 at 8 MHz, with every parameter typical.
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

/// The fault that a conversion with `admux` stops the chip with.
fn refused(adcsra: u8, admux: u8) -> Fault {
    let mut mcu = idle(tiny().temperature(25.0));
    set(&mut mcu, ADMUX, admux);
    set(&mut mcu, ADCSRA, adcsra);
    run_for(&mut mcu, 3_000).unwrap_err()
}

fn undefined(what: &'static str) -> Fault {
    in_u1(PART, in_peripheral("ADC", PeripheralFault::Undefined { what }))
}

/// Table 17-4: MUX3:0 from 0000 to 0111 converts ADC0 to ADC7, of which ADC6
/// and ADC7 are PA0 and PA1.
#[test]
fn each_channel_converts_its_own_pin() {
    for channel in 0..8 {
        let pins =
            [0, 1, 2, 3, 4, 5, 6, 7].map(|n| (PINS[n], if n == channel { 2.5 } else { 1.0 }));
        assert_eq!(converted(tiny(), VCC_REF | channel as u8, 0, &pins), 512, "ADC{channel}");
    }
}

/// Table 17-3: REFS0 clear is the internal 1.1 V reference, VINT of table 22-6,
/// and set AVCC.
#[test]
fn refs0_selects_the_internal_reference_or_avcc() {
    assert_eq!(converted(tiny(), INTERNAL, 0, &[("PC0", 0.551)]), 512);
    assert_eq!(converted(tiny(), VCC_REF, 0, &[("PC0", 0.551)]), 112);
    let low = tiny().param("VINT", Param::Minimum).unwrap();
    assert_eq!(converted(low, INTERNAL, 0, &[("PC0", 0.501)]), 513);
}

/// Table 17-4: MUX3:0 at 1110 converts the bandgap reference, and at 1111 GND.
#[test]
fn the_bandgap_and_gnd_are_channels_of_their_own() {
    assert_eq!(converted(tiny(), VCC_REF | VBG, 0, &[]), 225);
    assert_eq!(converted(tiny(), VCC_REF | GND, 0, &[]), 0);
}

/// Table 17-2: the temperature sensor typically reads 230 at -40 °C, 300 at 25
/// °C and 370 at 85 °C.
#[test]
fn the_temperature_sensor_reads_the_codes_of_table_17_2() {
    for (celsius, code) in [(-40.0, 230), (25.0, 300), (85.0, 370)] {
        let board = tiny().temperature(celsius);
        assert_eq!(converted(board, INTERNAL | SENSOR, 0, &[]), code, "{celsius} °C");
    }
}

/// Section 17.12: "The internal 1.1V voltage reference must also be selected
/// for the ADC voltage reference source in the temperature sensor measurement".
#[test]
fn the_temperature_sensor_needs_the_internal_reference() {
    let what = "the ADC's temperature sensor without the 1.1 V reference (REFS)";
    assert_eq!(refused(START, VCC_REF | SENSOR), undefined(what));
}

/// Table 17-4 has MUX3:0 from 1001 to 1101 reserved.
#[test]
fn the_reserved_channels_fault() {
    for channel in 0b1001..=0b1101 {
        let what = "an ADC conversion of a reserved channel (MUX3:0)";
        assert_eq!(refused(START, VCC_REF | channel), undefined(what));
    }
}

/// Note 2 of table 17-4: "After switching to internal voltage reference the ADC
/// requires a settling time of 1ms before measurements are stable. [...] The
/// ADC must be enabled during the settling time."
#[test]
fn a_conversion_within_1_ms_of_selecting_the_internal_reference_is_a_finding() {
    for (admux, wait, findings) in [
        (INTERNAL | GND, 7_900, vec![FindingKind::SetupTime]),
        (INTERNAL | GND, 8_000, vec![]),
        (VCC_REF | VBG, 7_900, vec![FindingKind::SetupTime]),
        (VCC_REF | VBG, 8_000, vec![]),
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
        assert_eq!(kinds(&mcu), findings, "{admux:#010b} after {wait} cycles");
    }
}

/// Sections 17.13.1, 17.13.4 and 17.13.5: bits 7 and 4 of ADMUX, and 7 and 5 to
/// 3 of ADCSRB, read as zero. DIDR0 has all eight.
#[test]
fn the_reserved_bits_read_as_zero() {
    let mut mcu = idle(tiny());
    for (register, expected) in [(ADMUX, 0b0110_1111), (ADCSRB, 0b0100_0111), (DIDR0, 0xFF)] {
        set(&mut mcu, register, 0xFF);
        assert_eq!(get(&mut mcu, register), expected, "{register:#x}");
    }
}

/// Section 16.1 and table 16-1: with ACME set and ADEN clear, MUX2:0 select the
/// comparator's negative input from ADC0 to ADC7. With either not so it is
/// AIN1.
#[test]
fn acme_has_the_adcs_multiplexer_select_the_negative_input() {
    let aco = |adcsra, adcsrb, channel: usize| {
        let mut mcu = idle(tiny());
        hold(&mut mcu, "PD6", 2.0);
        hold(&mut mcu, "PD7", 3.0);
        for (other, pin) in PINS.iter().enumerate() {
            hold(&mut mcu, pin, if other == channel { 1.0 } else { 3.0 });
        }
        set(&mut mcu, ADMUX, channel as u8);
        set(&mut mcu, ADCSRB, adcsrb);
        set(&mut mcu, ADCSRA, adcsra);
        run_for(&mut mcu, 200).unwrap();
        get(&mut mcu, ACSR) & ACO != 0
    };
    for channel in 0..8 {
        assert!(aco(0, ACME, channel), "ADC{channel}");
        assert!(!aco(0, 0, channel), "ADC{channel} without ACME");
        assert!(!aco(ADEN | BY_64, ACME, channel), "ADC{channel} with ADEN");
    }
}

/// Section 17.5 and table 17-1: the first conversion takes 25 cycles of the
/// ADC's clock.
#[test]
fn the_first_conversion_takes_25_cycles_of_the_adcs_clock() {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PC0", 1.0);
    set(&mut mcu, ADMUX, VCC_REF);
    let from = mcu.cycles();
    set(&mut mcu, ADCSRA, START);
    let took = until_adif(&mut mcu) - from;
    // The conversion starts at the next edge of the ADC's clock.
    assert!((25 * 64..26 * 64 + 8).contains(&took), "{took}");
}
