//! The ADC and the analog comparator of the ATtiny167 where they differ from
//! the ATtiny84A's: chapters 17 and 18 of DS40002167A, at 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;

use super::*;
use crate::asm::Asm;
use crate::attiny167::{PART, device};
use crate::testing::build_for;

// The registers' addresses in data memory, chapter 24.
const PINA: u16 = 0x20;
const DDRA: u16 = 0x21;
const PORTA: u16 = 0x22;
const PINB: u16 = 0x23;
const DDRB: u16 = 0x24;
const PORTB: u16 = 0x25;
const TIFR1: u16 = 0x36;
const EIFR: u16 = 0x3C;
const ACSR: u16 = 0x50;
const SMCR: u16 = 0x53;
const WDTCR: u16 = 0x60;
const EICRA: u16 = 0x69;
const AMISCR: u16 = 0x77;
const ADCL: u16 = 0x78;
const ADCH: u16 = 0x79;
const ADCSRA: u16 = 0x7A;
const ADCSRB: u16 = 0x7B;
const ADMUX: u16 = 0x7C;
const DIDR0: u16 = 0x7E;
const DIDR1: u16 = 0x7F;
const TCCR1B: u16 = 0x81;
const TCNT1L: u16 = 0x84;
const OCR1AL: u16 = 0x88;
const OCR1BL: u16 = 0x8A;

/// REFS1:0 of ADMUX for AVCC or AREF, 1.1 V and 2.56 V (table 17-4).
const EXTERNAL: u8 = 0b00 << 6;
const V1_1: u8 = 0b01 << 6;
const V2_56: u8 = 0b11 << 6;
/// AREFEN of AMISCR.
const AREFEN: u8 = 1 << 2;

/// MUX4:0 of the channels without a pin (table 17-5).
const SENSOR: u8 = 0b0_1011;
const BANDGAP: u8 = 0b0_1100;
const QUARTER: u8 = 0b0_1101;
const GROUND: u8 = 0b0_1110;

/// BIN and ACME of ADCSRB (section 17.11.4).
const BIN: u8 = 1 << 7;
const ACME: u8 = 1 << 6;
/// ACIRS of ACSR (section 18.2.2).
const ACIRS: u8 = 1 << 6;

/// ADPS for clocks of the ADC of 125 kHz.
const BY_64: u8 = 0b110;
/// The cycles of the chip's clock in one of the ADC's.
const ADC_CYCLE: u64 = 64;
/// ADCSRA for a conversion.
const START: u8 = ADEN | ADSC | BY_64;

/// The pins of ADC0 to ADC10 (table 17-5).
const PINS: [&str; 11] =
    ["PA0", "PA1", "PA2", "PA3", "PA4", "PA5", "PA6", "PA7", "PB5", "PB6", "PB7"];

/// An ATtiny167 at 8 MHz, with every parameter typical and PB7 an I/O pin.
fn tiny() -> Board {
    Board::new(device())
        .unprogram("CKDIV8")
        .program("RSTDISBL")
        .skip_start_up()
        .params(Param::Typical)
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

/// A chip of `board` with AMISCR, ADCSRB and ADMUX as given, the ADC enabled,
/// the pins at `pins`, and any reference settled.
fn ready(board: Board, [amiscr, adcsrb, admux]: [u8; 3], pins: &[(&str, f64)]) -> Standalone {
    let mut mcu = idle(board);
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    for (addr, value) in
        [(AMISCR, amiscr), (ADCSRB, adcsrb), (ADMUX, admux), (ADCSRA, ADEN | BY_64)]
    {
        set(&mut mcu, addr, value);
    }
    run_for(&mut mcu, 1_000).unwrap();
    mcu
}

/// The result of a conversion with them.
fn converted(board: Board, registers: [u8; 3], pins: &[(&str, f64)]) -> u16 {
    let mut mcu = ready(board, registers, pins);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [], "{registers:x?}");
    result(&mut mcu)
}

/// The fault that such a conversion stops the chip with, whose supply is `vcc`.
fn refused_at(vcc: f64, registers: [u8; 3], pins: &[(&str, f64)]) -> Fault {
    let mut mcu = ready(tiny(), registers, pins);
    mcu.volts_set(vcc);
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

/// Table 17-5: MUX4:0 0 to 10 are ADC0 to ADC10, on port A and PB5 to PB7.
#[test]
fn each_channel_converts_its_own_pin() {
    for channel in 0..11 {
        let volts = |n: usize| if n == channel { 1.25 } else { 3.75 };
        let pins: Vec<_> = (0..11).map(|n| (PINS[n], volts(n))).collect();
        assert_eq!(converted(tiny(), [0, 0, channel as u8], &pins), 256, "ADC{channel}");
    }
}

/// Table 17-5: the bandgap reference, a quarter of AVCC and 0 V are channels of
/// their own, and 0 1111 is reserved.
#[test]
fn the_bandgap_a_quarter_of_avcc_and_0_v_are_channels() {
    assert_eq!(converted(tiny(), [0, 0, BANDGAP], &[]), 225);
    assert_eq!(converted(tiny(), [0, 0, QUARTER], &[]), 256);
    assert_eq!(converted(tiny(), [0, 0, V2_56 | QUARTER], &[]), 500);
    assert_eq!(converted(tiny(), [0, 0, GROUND], &[]), 0);
    let fault = undefined_in_adc("an ADC conversion of a reserved channel (MUX4:0)");
    assert_eq!(refused_at(VCC, [0, 0, 0b0_1111], &[]), fault);
}

/// Table 17-4: AVCC, AREF on PA7 with AREFEN, 1.1 V and 2.56 V. REFS1 does not
/// matter to the first two.
#[test]
fn refs_and_arefen_select_the_reference() {
    let pins = [("PA1", 0.5505)];
    let with_aref = [("PA1", 0.5505), ("PA7", 2.5)];
    for refs in [EXTERNAL, 0b10 << 6] {
        assert_eq!(converted(tiny(), [0, 0, refs | 1], &pins), 112);
        assert_eq!(converted(tiny(), [AREFEN, 0, refs | 1], &with_aref), 225);
    }
    for (refs, code) in [(V1_1, 512), (V2_56, 220)] {
        assert_eq!(converted(tiny(), [0, 0, refs | 1], &pins), code, "{refs:#010b}");
        let what = "an internal reference of the ADC with AREF enabled (REFS, AREFEN)";
        let fault = refused_at(VCC, [AREFEN, 0, refs | 1], &with_aref);
        assert_eq!(fault, undefined_in_adc(what));
    }
}

/// Table 22-10: the 2.56 V reference takes a VCC above 3 V.
#[test]
fn the_2_56_v_reference_needs_3_v() {
    let fault = undefined_in_adc("the ADC's 2.56 V reference with VCC below 3 V (REFS)");
    assert_eq!(refused_at(2.9, [0, 0, V2_56 | GROUND], &[]), fault);
}

/// Table 9-3 and section 9.3.3: AREF is on PA7, whose pull-up and output driver
/// are off when "the pin is used as an external reference".
#[test]
fn arefen_takes_pa7_from_its_port() {
    for ddr in [1 << 7, 0] {
        let mut mcu = idle(tiny());
        set(&mut mcu, PORTA, 1 << 7);
        set(&mut mcu, DDRA, ddr);
        let pa7 = mcu.pad("PA7").unwrap();
        for (amiscr, level) in [(0, Level::High), (AREFEN, Level::Floating), (0, Level::High)] {
            set(&mut mcu, AMISCR, amiscr);
            assert_eq!(get(&mut mcu, AMISCR), amiscr);
            run_for(&mut mcu, 4).unwrap();
            assert_eq!(mcu.nets().level(pa7), level, "{amiscr:#010b}, DDRA {ddr:#x}");
        }
    }
}

/// Section 17.11.1: when REFS "are changed, the next conversion will take 25
/// ADC clock cycles". Table 17-1 has the first at 25 and others at 13.
#[test]
fn the_conversion_after_a_change_of_refs_takes_25_cycles() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUX, GROUND);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
    for refs in [V1_1, V2_56, EXTERNAL] {
        set(&mut mcu, ADMUX, refs | GROUND);
        assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13], "{refs:#x}");
    }
    set(&mut mcu, ADMUX, EXTERNAL | QUARTER);
    assert_eq!(takes(&mut mcu), 13, "MUX4:0 alone");
}

/// Table 17-1 has one conversion time for all channels, without the wait of the
/// ATmega's differential ones for every second edge of the ADC's clock.
#[test]
fn a_differential_conversion_takes_13_cycles_from_any_edge() {
    let mut mcu = ready(tiny(), [0, BIN, 0b1_0000], &[("PA0", 1.0), ("PA1", 1.0)]);
    assert_eq!(takes(&mut mcu), 25);
    for _ in 0..4 {
        run_for(&mut mcu, ADC_CYCLE).unwrap();
        assert_eq!(takes(&mut mcu), 13);
    }
}

/// Table 17-5, from 1 0000 on: the inputs of the channels, which come in pairs
/// with the gains 8 and 20.
const PAIRS: [(usize, usize); 8] =
    [(0, 1), (1, 2), (2, 3), (4, 5), (5, 6), (6, 7), (8, 9), (9, 10)];

/// Section 17.8.3: a bipolar result is (VPOS - VNEG) · 512 / VREF · GAIN, in
/// two's complement.
#[test]
fn each_differential_channel_has_its_inputs_and_gain() {
    // No two pairs have the same difference, and none exceeds VCC.
    const MARKS: [u8; 11] = [0, 1, 4, 13, 28, 33, 47, 54, 64, 70, 72];
    for (mux, (positive, negative)) in (0b1_0000..).step_by(2).zip(PAIRS) {
        for (mux, gain) in [(mux, 8.0), (mux | 1, 20.0)] {
            let volts = |n: usize| 0.2 + f64::from(MARKS[n]) * 0.063 / gain;
            let pins: Vec<_> = (0..11).map(|n| (PINS[n], volts(n))).collect();
            let code = (volts(positive) - volts(negative)) * gain * 512.0 / VCC;
            let code = code.floor() as i16 as u16 & 0x3FF;
            assert_eq!(converted(tiny(), [0, BIN, mux], &pins), code, "{mux:#07b}");
        }
    }
}

/// Section 17.8.2: without BIN the result is (VPOS - VNEG) · 1024 / VREF ·
/// GAIN. Section 17.11.4 has a negative difference "saturated to the voltage
/// reference", which section 17.8.2 has at 0.
#[test]
fn a_unipolar_differential_result_is_in_1024ths_of_the_reference() {
    let pins = |pa0| [("PA0", pa0), ("PA1", 2.0)];
    for (pa0, mux, code) in
        [(2.156_25, 0b1_0000, 256), (2.062_5, 0b1_0001, 256), (3.0, 0b1_0001, 1023)]
    {
        assert_eq!(converted(tiny(), [0, 0, mux], &pins(pa0)), code, "{pa0} V, {mux:#07b}");
    }
    let what = "a differential ADC conversion of a negative voltage in unipolar mode (ADCSRB BIN)";
    assert_eq!(refused_at(VCC, [0, 0, 0b1_0000], &pins(1.9)), undefined_in_adc(what));
}

/// Table 17-2: 0x00F6 at -40 °C, 0x0144 at 25 °C and "0c01B8" at 85 °C, which
/// is 0x01B8 with a misprint. Section 17.9: "The internal 1.1V voltage
/// reference must also be selected".
#[test]
fn the_temperature_sensor_needs_the_1_1_v_reference() {
    for (celsius, code) in [(-40.0, 0xF6), (25.0, 0x144), (85.0, 0x1B8)] {
        let board = tiny().temperature(celsius);
        assert_eq!(converted(board, [0, 0, V1_1 | SENSOR], &[]), code, "{celsius} °C");
    }
    let what = "the ADC's temperature sensor without the 1.1 V reference (REFS)";
    for refs in [EXTERNAL, V2_56] {
        assert_eq!(refused_at(VCC, [0, 0, refs | SENSOR], &[]), undefined_in_adc(what));
    }
}

/// Sections 17.11.1, 17.11.4 and 17.11.7: ADLAR is bit 5 of ADMUX, whose bits
/// are all R/W. Bit 3 of ADCSRB is reserved, and bits 7 to 3 of AMISCR.
#[test]
fn admux_adcsrb_and_amiscr_have_the_bits_of_their_sections() {
    let mut mcu = idle(tiny());
    for (register, written, kept) in
        [(ADMUX, 0xFF, 0xFF), (ADCSRB, 0xFF, 0b1111_0111), (AMISCR, 0b1111_1100, AREFEN)]
    {
        set(&mut mcu, register, written);
        assert_eq!(get(&mut mcu, register), kept);
        set(&mut mcu, register, 0);
    }
    hold(&mut mcu, "PA1", 3.76);
    set(&mut mcu, ADMUX, 1);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(result(&mut mcu), 770);
    set(&mut mcu, ADMUX, 1 << 5 | 1);
    assert_eq!(result(&mut mcu), 770 << 6);
}

/// The current source of section 16.2 and the reference's output of section
/// 17.10, whose resistance the datasheet does not give, have no model.
#[test]
fn the_current_source_and_the_reference_on_xref_are_not_modelled() {
    for (amiscr, what) in [
        (0b001, "the current source (AMISCR ISRCEN)"),
        (0b010, "the ADC's internal reference on XREF (AMISCR XREFEN)"),
    ] {
        let mut mcu = idle(tiny());
        let fault = in_u1(PART, in_peripheral("ADC", PeripheralFault::Unmodelled { what }));
        assert_eq!(mcu.write(u32::from(AMISCR), Size::Byte, amiscr), Err(fault));
    }
}

/// Sections 17.11.5 and 17.11.6: DIDR0 has ADC7D to ADC0D, for port A, and
/// DIDR1 ADC10D to ADC8D in bits 6 to 4, for PB7 to PB5.
#[test]
fn didr0_and_didr1_disable_the_digital_inputs() {
    let mut mcu = idle(tiny());
    for port in [PORTA, PORTB] {
        set(&mut mcu, port, 0xFF);
    }
    run_for(&mut mcu, 4).unwrap();
    for bit in 0..8 {
        set(&mut mcu, DIDR0, 1 << bit);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!([PINA, PINB].map(|pin| get(&mut mcu, pin)), [!(1 << bit), 0xFF]);
    }
    set(&mut mcu, DIDR0, 0);
    for bit in 4..7 {
        set(&mut mcu, DIDR1, 1 << bit);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!([PINA, PINB].map(|pin| get(&mut mcu, pin)), [0xFF, !(2 << bit)]);
    }
    set(&mut mcu, DIDR1, 0xFF);
    assert_eq!(get(&mut mcu, DIDR1), 0b0111_0000);
}

/// The result of the conversion that the source `adts` starts once `event` has
/// happened, and not before.
fn triggered(adts: u8, event: impl FnOnce(&mut Standalone)) -> u16 {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PA0", 1.25);
    set(&mut mcu, PORTB, 1 << 6);
    run_for(&mut mcu, 8).unwrap();
    for (addr, value) in
        [(EICRA, 0b10), (OCR1AL, 0x10), (OCR1BL, 0x10), (EIFR, 0xFF), (TIFR1, 0xFF)]
    {
        set(&mut mcu, addr, value);
    }
    set(&mut mcu, ADCSRB, adts);
    set(&mut mcu, ADCSRA, ADEN | ADATE | BY_64);
    run_for(&mut mcu, 4_000).unwrap();
    assert!(!adc(&mcu, |regs| regs.adif), "{adts:#05b}");
    event(&mut mcu);
    until_adif(&mut mcu);
    result(&mut mcu)
}

/// Table 17-7: INT0, Timer/Counter1's compare match A, overflow, compare match
/// B and capture, and the watchdog start conversions. Section 17.4: they do so
/// with their interrupts disabled.
#[test]
fn each_auto_trigger_source_starts_a_conversion() {
    let low = |mcu: &mut Standalone| {
        // PB6 as an output, which its port drives low.
        set(mcu, PORTB, 0);
        set(mcu, DDRB, 1 << 6);
    };
    let counting = |mcu: &mut Standalone| set(mcu, TCCR1B, 1);
    // From 0xFF00, which misses both compare units.
    let overflowing = |mcu: &mut Standalone| {
        set(mcu, TCNT1L + 1, 0xFF);
        set(mcu, TCNT1L, 0x20);
        set(mcu, TCCR1B, 1);
    };
    let captured = |mcu: &mut Standalone| {
        // A falling edge on PA4.
        set(mcu, PORTA, 1 << 4);
        set(mcu, DDRA, 1 << 4);
        run_for(mcu, 8).unwrap();
        set(mcu, PORTA, 0);
    };
    // WDIE, for the interrupt mode, in which a time-out sets WDIF: after 16 ms,
    // or 128,000 cycles.
    let watchdog = |mcu: &mut Standalone| {
        set(mcu, WDTCR, 1 << 6);
        run_for(mcu, 125_000).unwrap();
        assert!(!adc(mcu, |regs| regs.adif));
    };
    assert_eq!(triggered(0b010, low), 256, "INT0");
    assert_eq!(triggered(0b011, counting), 256, "compare match A");
    assert_eq!(triggered(0b100, overflowing), 256, "overflow");
    assert_eq!(triggered(0b101, counting), 256, "compare match B");
    assert_eq!(triggered(0b110, captured), 256, "capture");
    assert_eq!(triggered(0b111, watchdog), 256, "the watchdog");
}

/// A trigger that the watchdog drives, with a sleep mode that stops the ADC's
/// clock, has no defined conversion.
#[test]
fn power_down_with_the_watchdog_as_the_trigger_faults() {
    let mut mcu = build_for(tiny(), |a| {
        a.ldi(16, 0b111).sts(ADCSRB, 16).ldi(16, ADEN | ADATE | BY_64).sts(ADCSRA, 16);
        a.ldi(16, 0b10 << 1 | 1).sts(SMCR, 16).sleep().halt();
    });
    let what = "a sleep mode that stops the ADC's clock with the watchdog triggering it (ADTS)";
    assert_eq!(mcu.run(100), Err(undefined_in_adc(what)));
}

// ---- the analog comparator ----

/// ACO as ACSR reads it, with ACSR, ADCSRA, ADMUX and ADCSRB, and the pins as
/// given, and the kinds of the findings.
fn aco(registers: [u8; 4], pins: &[(&str, f64)]) -> (bool, Vec<FindingKind>) {
    let mut mcu = idle(tiny());
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    for (addr, value) in [ACSR, ADCSRA, ADMUX, ADCSRB].into_iter().zip(registers) {
        set(&mut mcu, addr, value);
    }
    run_for(&mut mcu, 1_000).unwrap();
    (get(&mut mcu, ACSR) & ACO != 0, kinds(&mcu))
}

/// Chapter 18: ACO is set while the positive pin, AIN1 on PA7, is above the
/// negative pin, AIN0 on PA6. Table 18-1: so it is with ACME clear, or ADEN
/// set.
#[test]
fn aco_is_set_while_ain1_is_above_ain0() {
    for (ain1, ain0, high) in [(3.0, 2.0, true), (2.0, 3.0, false)] {
        let pins = [("PA7", ain1), ("PA6", ain0), ("PA0", if high { 0.5 } else { 4.5 })];
        for (adcsra, adcsrb) in [(0, 0), (ADEN | BY_64, 0), (ADEN | BY_64, ACME)] {
            assert_eq!(aco([0, adcsra, 0, adcsrb], &pins), (high, vec![]), "{adcsrb:#x}");
        }
    }
}

/// Table 18-1: with ACME set and ADEN clear MUX4:0 select ADC0 to ADC10 for the
/// positive input. "This doesn't make sense - Don't use" says it of the others.
#[test]
fn acme_has_the_adcs_multiplexer_select_the_positive_input() {
    for (channel, pin) in (0..).zip(PINS).filter(|&(_, pin)| pin != "PA6") {
        for (volts, high) in [(3.0, true), (2.0, false)] {
            let mut pins = PINS.map(|other| (other, 5.0 - volts));
            pins.iter_mut().find(|(other, _)| *other == pin).unwrap().1 = volts;
            pins.iter_mut().find(|(other, _)| *other == "PA6").unwrap().1 = 2.5;
            assert_eq!(aco([0, 0, channel, ACME], &pins), (high, vec![]), "ADC{channel}");
        }
    }
    for mux in [SENSOR, QUARTER, 0b1_0000] {
        let (_, kinds) = aco([0, 0, mux, ACME], &PINS.map(|pin| (pin, 2.0)));
        assert_eq!(kinds, [FindingKind::UndefinedRegister], "{mux:#07b}");
    }
}

/// Table 18-2: with ACIRS the negative input is 2.56 V, or a half, a quarter or
/// an eighth of it, as ACIR1:0 select, if REFS select the 2.56 V reference. The
/// others are reserved.
#[test]
fn acirs_puts_a_part_of_2_56_v_on_the_negative_input() {
    for (acir, volts) in [(0b00, 2.56), (0b01, 1.28), (0b10, 0.64), (0b11, 0.32)] {
        for (above, high) in [(0.01, true), (-0.01, false)] {
            // AIN0 at the other side does not matter.
            let pins = [("PA7", volts + above), ("PA6", if high { 4.5 } else { 0.0 })];
            let registers = [ACIRS, 0, V2_56, acir << 4];
            assert_eq!(aco(registers, &pins), (high, vec![]), "{volts} V");
        }
    }
    for refs in [EXTERNAL, V1_1, 0b10 << 6] {
        let (_, kinds) = aco([ACIRS, 0, refs, 0], &[("PA7", 2.0), ("PA6", 1.0)]);
        assert_eq!(kinds, [FindingKind::UndefinedRegister], "{refs:#x}");
    }
}
