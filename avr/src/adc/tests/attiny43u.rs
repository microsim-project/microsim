//! The ADC and the analog comparator of the ATtiny43U where they differ from
//! the other chips': chapters 15 and 16 of doc8048C, at 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;
use microsim_core::sim::net::Element;
use microsim_core::units::Resistance;

use super::*;
use crate::asm::Asm;
use crate::attiny43u::{PART, device};
use crate::testing::build_for;

// The registers' addresses in data memory, chapter 22.
const DIDR0: u16 = 0x21;
const ADCSRB: u16 = 0x23;
const ADCL: u16 = 0x24;
const ADCH: u16 = 0x25;
const ADCSRA: u16 = 0x26;
const ADMUX: u16 = 0x27;
const ACSR: u16 = 0x28;
const DDRB: u16 = 0x37;
const PORTB: u16 = 0x38;
const PINA: u16 = 0x39;
const PORTA: u16 = 0x3B;
const OCR1B: u16 = 0x4B;
const OCR1A: u16 = 0x4C;
const TCNT1: u16 = 0x4D;
const TCCR1B: u16 = 0x4E;
const TCNT0: u16 = 0x52;
const TCCR0B: u16 = 0x53;
const MCUCR: u16 = 0x55;
const OCR0A: u16 = 0x56;
const OCR0B: u16 = 0x5C;

/// ADMUX's REFS for the reference of 1.1 V (table 16-3). Without it, it is VCC.
const VINT: u8 = 1 << 6;

/// MUX2:0 for GND, the internal reference, VBAT and the temperature sensor
/// (table 16-4).
const GND: u8 = 0b100;
const INTERNAL: u8 = 0b101;
const BATTERY: u8 = 0b110;
const SENSOR: u8 = 0b111;

const ADLAR: u8 = 1 << 4;

/// ADPS for a clock of the ADC of 125 kHz.
const BY_64: u8 = 0b110;
/// The cycles of the chip's clock in one of the ADC's.
const ADC_CYCLE: u64 = 64;

/// ADCSRA for a conversion.
const START: u8 = ADEN | ADSC | BY_64;

/// The pins of ADC0 to ADC3 (table 11-3).
const PINS: [&str; 4] = ["PA0", "PA1", "PA2", "PA3"];

/// The fault of a read of ADCSRB that the boost converter would decide.
const BOOST: &str = "the boost converter, whose status is in ADCSRB (BS), unless VBAT is held \
                     below its shutdown voltage";

/// An ATtiny43U at 8 MHz, with every parameter typical.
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

/// The result of a conversion with `admux`, the reference settled, with the
/// pins at `pins`.
fn converted(board: Board, admux: u8, pins: &[(&str, f64)]) -> u16 {
    let mut mcu = idle(board);
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    set(&mut mcu, ADMUX, admux);
    set(&mut mcu, ADCSRA, ADEN | BY_64);
    run_for(&mut mcu, 8_100).unwrap();
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [], "{admux:#010b}");
    result(&mut mcu)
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

/// Table 16-4: MUX2:0 0 to 3 are ADC0 to ADC3, on PA0 to PA3. Section 16.11:
/// the result is VIN · 1024 / VREF.
#[test]
fn each_channel_converts_its_own_pin() {
    for channel in 0..4 {
        let volts = |n: usize| if n == channel { 1.25 } else { 3.75 };
        let pins: Vec<_> = (0..4).map(|n| (PINS[n], volts(n))).collect();
        assert_eq!(converted(tiny(), channel as u8, &pins), 256, "ADC{channel}");
    }
}

/// Table 16-4: 0 V and the internal reference of 1.1 V are channels of their
/// own. 1.1 V of 5 V is 225.28.
#[test]
fn gnd_and_the_internal_reference_are_channels() {
    assert_eq!(converted(tiny(), GND, &[]), 0);
    assert_eq!(converted(tiny(), INTERNAL, &[]), 225);
    assert_eq!(converted(tiny(), VINT | INTERNAL, &[]), 0x3FF);
}

/// Table 16-3: REFS 0 is VCC and 1 the internal reference of 1.1 V.
#[test]
fn refs_selects_vcc_or_the_internal_reference() {
    for (refs, code) in [(0, 112), (VINT, 512)] {
        assert_eq!(converted(tiny(), refs | 1, &[("PA1", 0.5505)]), code, "{refs:#010b}");
    }
}

/// Table 16-4 and figure 16-1, whose block "1/2" is between VBAT and the
/// multiplexer. 0.75 V is 698 of 1.1 V, and 1.5 V is 307 of 5 V.
#[test]
fn half_of_vbat_is_a_channel() {
    assert_eq!(converted(tiny(), VINT | BATTERY, &[("VBAT", 1.5)]), 698);
    assert_eq!(converted(tiny(), BATTERY, &[("VBAT", 3.0)]), 307);
}

/// Table 16-4, note 2: "a current will flow from VBAT to ground via a 100kΩ
/// resistor divider as long as this channel is selected". Through 100 kΩ of its
/// own a battery of 3 V has half of that on VBAT. Section 16.3: "Voltage
/// reference and input channel selections will not go into effect until ADEN is
/// set."
#[test]
fn the_divider_loads_vbat_while_its_channel_is_selected() {
    let mut mcu = idle(tiny());
    let (vbat, gnd) = (mcu.pad("VBAT").unwrap(), mcu.rails.gnd);
    let mut bench = mcu.sim.component_build("BT1", None).on(mcu.rails);
    let battery = bench.net_add("CELL");
    let resistance = Resistance::from_ohms(100_000);
    let ends = [battery, vbat];
    bench.element_add(Element::Resistor { ends, resistance });
    mcu.sim.source_add(battery, gnd, 3.0);
    let mut volts = |admux: u8, adcsra: u8| {
        set(&mut mcu, ADMUX, admux);
        set(&mut mcu, ADCSRA, adcsra);
        run_for(&mut mcu, 4).unwrap();
        mcu.sim.voltage(vbat, gnd).unwrap()
    };
    let near = |volts: f64, expected: f64| (volts - expected).abs() < 1e-6;
    assert!(near(volts(BATTERY, 0), 3.0));
    assert!(near(volts(BATTERY, ADEN), 1.5));
    assert!(near(volts(BATTERY - 1, ADEN), 3.0));
    assert!(near(volts(BATTERY, ADEN), 1.5));
    assert!(near(volts(BATTERY, 0), 3.0));
}

/// The divider pulls a VBAT with nothing on it to 0 V.
#[test]
fn a_vbat_with_nothing_on_it_converts_to_0() {
    assert_eq!(converted(tiny(), BATTERY, &[]), 0);
}

/// Table 16-2: 230 LSB at -40 °C, 300 at 25 °C and 370 at 85 °C, against 1.1 V
/// (section 16.12).
#[test]
fn the_temperature_sensor_reads_as_the_typical_case() {
    for (celsius, code) in [(-40.0, 230), (25.0, 300), (85.0, 370)] {
        let board = tiny().temperature(celsius);
        assert_eq!(converted(board, VINT | SENSOR, &[]), code, "{celsius} °C");
    }
}

/// Section 16.12: "The internal 1.1V reference must also be selected".
#[test]
fn the_temperature_sensor_without_the_internal_reference_faults() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUX, SENSOR);
    set(&mut mcu, ADCSRA, START);
    let what = "the ADC's temperature sensor without the 1.1 V reference (REFS)";
    assert_eq!(run_for(&mut mcu, 3_000), Err(undefined_in_adc(what)));
}

/// Table 16-1: the first conversion takes 25 cycles of the ADC's clock and the
/// others 13. Section 16.6.2 has the first after a change of the reference
/// inaccurate, and not longer.
#[test]
fn a_change_of_refs_does_not_make_a_conversion_longer() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUX, GND);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
    set(&mut mcu, ADMUX, VINT | GND);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [13, 13]);
}

/// Table 16-4, note 1: "After switching to internal voltage reference the ADC
/// requires a settling time of 1ms before measurements are stable. [...] The
/// ADC must be enabled during the settling time."
#[test]
fn a_conversion_within_1_ms_of_selecting_the_internal_reference_is_a_finding() {
    for (admux, wait, findings) in [
        (VINT | GND, 7_900, vec![FindingKind::SetupTime]),
        (VINT | GND, 8_000, vec![]),
        (INTERNAL, 7_900, vec![FindingKind::SetupTime]),
        (INTERNAL, 8_000, vec![]),
        (GND, 0, vec![]),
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

/// Section 16.13.4: ADLAR is bit 4 of ADCSRB, and "will affect the ADC Data
/// Register immediately".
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

/// Section 16.13.1: ADMUX has REFS and MUX2:0, and the others read as zero.
#[test]
fn admux_has_refs_and_three_bits_of_mux() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUX, 0xFF);
    assert_eq!(get(&mut mcu, ADMUX), VINT | 0b111);
}

/// Section 8.11.1: BS, bit 7 of ADCSRB, is zero in stop mode, which section
/// 8.2.1 has the boost converter in with VBAT below VSTOP, 0.5 V typically
/// (table 20-7). It is read-only. With any other VBAT the converter decides,
/// which has no model.
#[test]
fn bs_reads_as_zero_while_vbat_keeps_the_boost_converter_off() {
    let read = |vbat: Option<f64>| {
        let mut mcu = idle(tiny());
        if let Some(volts) = vbat {
            hold(&mut mcu, "VBAT", volts);
        }
        set(&mut mcu, ADCSRB, 1 << 7 | ACME | ADLAR | 0b101);
        run_for(&mut mcu, 4).unwrap();
        mcu.read(u32::from(ADCSRB), Size::Byte)
    };
    let bits = u32::from(ACME | ADLAR | 0b101);
    assert_eq!([read(Some(0.0)), read(Some(0.49))], [Ok(bits), Ok(bits)]);
    let fault = in_peripheral("ADC", PeripheralFault::Unmodelled { what: BOOST });
    let fault = Err(in_u1(PART, fault));
    assert_eq!(
        [read(None), read(Some(0.51)), read(Some(1.5))],
        [fault.clone(), fault.clone(), fault]
    );
}

/// Section 16.13.4: the reserved bits 5 and 3 "will always read what was
/// written" by the text, and are read-only by the table. Nothing says which it
/// is, so that a one there faults.
#[test]
fn a_one_in_a_reserved_bit_of_adcsrb_faults() {
    for bit in [5, 3] {
        let mut mcu = idle(tiny());
        let written = mcu.write(u32::from(ADCSRB), Size::Byte, 1 << bit);
        let fault = format!("{:?}", written.unwrap_err());
        assert!(fault.contains("a one written to a reserved bit of ADCSRB"), "{bit}: {fault}");
    }
}

/// Sections 15.2.3 and 16.13.5: DIDR0 disables the digital inputs of ADC0 to
/// ADC3, AIN0 and AIN1, PA0 to PA5, whose bits of PINA read as zero.
#[test]
fn didr0_disables_the_digital_inputs_of_pa0_to_pa5() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PORTA, 0x7F);
    set(&mut mcu, DIDR0, 0xFF);
    assert_eq!(get(&mut mcu, DIDR0), 0x3F);
    for bit in 0..6 {
        set(&mut mcu, DIDR0, 1 << bit);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!(get(&mut mcu, PINA) & 0x7F, 0x7F & !(1 << bit));
    }
}

/// The result of the conversion that the source `adts` starts once `event` has
/// happened, and not before.
fn triggered(adts: u8, setup: &[(u16, u8)], event: impl FnOnce(&mut Standalone)) -> u16 {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PA2", 1.25);
    hold(&mut mcu, "PA4", 1.0);
    let ain1 = hold(&mut mcu, "PA5", 2.0);
    // INT0, PB7, starts high.
    set(&mut mcu, PORTB, 1 << 7);
    run_for(&mut mcu, 8).unwrap();
    for &(register, value) in setup {
        set(&mut mcu, register, value);
    }
    set(&mut mcu, ADMUX, 2);
    set(&mut mcu, ADCSRB, adts);
    set(&mut mcu, ADCSRA, ADEN | ADATE | BY_64);
    run_for(&mut mcu, 4_000).unwrap();
    assert!(!adc(&mcu, |regs| regs.adif), "{adts:#05b}");
    mcu.sim.source_set(ain1, 0.5);
    if adts != 0b001 {
        run_for(&mut mcu, 4_000).unwrap();
        assert!(!adc(&mcu, |regs| regs.adif), "{adts:#05b}: not the comparator");
    }
    event(&mut mcu);
    until_adif(&mut mcu);
    result(&mut mcu)
}

/// Table 16-6: the analog comparator, INT0, Timer/Counter0's compare match A
/// and overflow, and Timer/Counter1's compare match A, overflow and compare
/// match B start conversions.
#[test]
fn each_auto_trigger_source_starts_a_conversion() {
    // Count from `from` for 32 cycles, which end before anything but the event.
    let count = |[tccrb, tcnt]: [u16; 2], from: u8| {
        move |mcu: &mut Standalone| {
            set(mcu, tcnt, from);
            set(mcu, tccrb, 1);
            run_for(mcu, 32).unwrap();
            set(mcu, tccrb, 0);
        }
    };
    let (timer0, timer1) = ([TCCR0B, TCNT0], [TCCR1B, TCNT1]);
    let (at_a0, idle0) = ([(OCR0A, 0x10), (OCR0B, 0x80)], [(OCR0A, 0x80), (OCR0B, 0x80)]);
    let idle1 = [(OCR1A, 0x80), (OCR1B, 0x80)];
    let (at_a1, at_b1) = ([(OCR1A, 0x10), (OCR1B, 0x80)], [(OCR1A, 0x80), (OCR1B, 0x10)]);
    // PB7 as an output, which its port drives low.
    let low = |mcu: &mut Standalone| {
        set(mcu, PORTB, 0);
        set(mcu, DDRB, 1 << 7);
    };
    assert_eq!(triggered(0b001, &[], |_| ()), 256, "the analog comparator");
    assert_eq!(triggered(0b010, &[(MCUCR, 0b10)], low), 256, "INT0");
    assert_eq!(triggered(0b011, &at_a0, count(timer0, 0)), 256, "TC0's compare match A");
    assert_eq!(triggered(0b100, &idle0, count(timer0, 0xF8)), 256, "TC0's overflow");
    assert_eq!(triggered(0b101, &at_a1, count(timer1, 0)), 256, "TC1's compare match A");
    assert_eq!(triggered(0b110, &idle1, count(timer1, 0xF8)), 256, "TC1's overflow");
    assert_eq!(triggered(0b111, &at_b1, count(timer1, 0)), 256, "TC1's compare match B");
}

// ---- the analog comparator ----

/// ACO as ACSR reads it, with ADCSRA, ADMUX, ADCSRB and ACSR, and the pins as
/// given, and the kinds of the findings.
fn aco(registers: [u8; 4], pins: &[(&str, f64)]) -> (bool, Vec<FindingKind>) {
    let mut mcu = idle(tiny());
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    for (addr, value) in [ADCSRA, ADMUX, ADCSRB, ACSR].into_iter().zip(registers) {
        set(&mut mcu, addr, value);
    }
    run_for(&mut mcu, 1_000).unwrap();
    (get(&mut mcu, ACSR) & ACO != 0, kinds(&mcu))
}

/// Chapter 15 and table 11-3: ACO is set while AIN0, PA4, is above AIN1, PA5.
/// Section 15.2.2: ACBG has the bandgap reference, of 1.1 V, in place of AIN0.
#[test]
fn the_comparator_compares_pa4_or_the_bandgap_with_pa5() {
    for (volts, high) in [(2.0, true), (3.0, false)] {
        assert_eq!(aco([0; 4], &[("PA4", 2.5), ("PA5", volts)]), (high, vec![]), "{volts} V");
    }
    for (volts, high) in [(1.0, true), (1.2, false)] {
        assert_eq!(aco([0, 0, 0, ACBG], &[("PA5", volts)]), (high, vec![]), "{volts} V");
    }
}

/// Table 15-1: with ACME set and ADEN clear, MUX2:0 000 to 011 select ADC0 to
/// ADC3 for the negative input. Otherwise it is AIN1.
#[test]
fn acme_has_the_adcs_multiplexer_select_the_negative_input() {
    for (channel, pin) in (0..).zip(PINS) {
        for (volts, high) in [(2.0, true), (3.0, false)] {
            let pins = [("PA4", 2.5), (pin, volts), ("PA5", 5.0 - volts)];
            assert_eq!(aco([0, channel, ACME, 0], &pins), (high, vec![]), "ADC{channel}");
            let enabled = [ADEN | BY_64, channel, ACME, 0];
            assert_eq!(aco(enabled, &pins), (!high, vec![]), "ADC{channel}, ADEN");
        }
    }
}

/// Table 15-1 has no negative input with MUX2 set, and section 15.1 has MUX1:0
/// alone select it, so that nobody knows ACO.
#[test]
fn acme_with_a_channel_that_is_no_pin_is_a_finding() {
    let pins = [("PA0", 1.0), ("PA4", 2.5), ("PA5", 3.0)];
    for channel in GND..=SENSOR {
        let (_, kinds) = aco([0, channel, ACME, 0], &pins);
        assert_eq!(kinds, [FindingKind::UndefinedRegister], "{channel:#05b}");
    }
}
