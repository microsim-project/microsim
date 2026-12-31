//! The ADC and the analog comparator of the ATtiny1634 where they differ from
//! the other chips': chapters 18 and 19 of doc8303H, at 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;

use super::*;
use crate::asm::Asm;
use crate::attiny1634::{PART, device};
use crate::testing::build_for;

// The registers' addresses in data memory, chapter 27.
const ADCL: u16 = 0x20;
const ADCH: u16 = 0x21;
const ADCSRB: u16 = 0x22;
const ADCSRA: u16 = 0x23;
const ADMUX: u16 = 0x24;
const ACSRB: u16 = 0x25;
const ACSRA: u16 = 0x26;
const PINC: u16 = 0x27;
const DDRC: u16 = 0x28;
const PUEC: u16 = 0x2A;
const PINB: u16 = 0x2B;
const PUEB: u16 = 0x2E;
const PINA: u16 = 0x2F;
const PUEA: u16 = 0x32;
const TCCR0B: u16 = 0x3A;
const WDTCSR: u16 = 0x50;
const MCUCR: u16 = 0x56;
const TIFR: u16 = 0x59;
const DIDR0: u16 = 0x60;
const DIDR1: u16 = 0x61;
const DIDR2: u16 = 0x62;
const OCR1BL: u16 = 0x6A;
const TCCR1B: u16 = 0x71;

/// REFS1:0 of ADMUX (table 19-3).
const V1_1: u8 = 0b10 << 6;
const EXTERNAL: u8 = 0b01 << 6;

/// MUX3:0 of the channels without a pin (table 19-4).
const GROUND: u8 = 0b1100;
const INTERNAL: u8 = 0b1101;
const SENSOR: u8 = 0b1110;

/// Bits of ACSRA and of ACSRB (sections 18.2.1 and 18.2.2).
const ACBG: u8 = 1 << 6;
const ACIC: u8 = 1 << 2;
const ACME: u8 = 1 << 2;

/// WDIE of WDTCSR, with which the watchdog runs.
const WDIE: u8 = 1 << 6;

/// ADPS for clocks of the ADC of 125 kHz.
const BY_64: u8 = 0b110;
/// The cycles of the chip's clock in one of the ADC's.
const ADC_CYCLE: u64 = 64;
/// ADCSRA for a conversion.
const START: u8 = ADEN | ADSC | BY_64;

/// The pins of AREF, AIN0 and AIN1 (table 10-3).
const AREF: &str = "PA0";
const AIN0: &str = "PA1";
const AIN1: &str = "PA2";

/// The pins of ADC0 to ADC11 (table 19-4).
const PINS: [&str; 12] =
    ["PA3", "PA4", "PA5", "PA6", "PA7", "PB0", "PB1", "PB2", "PB3", "PC0", "PC1", "PC2"];

/// An ATtiny1634 at 8 MHz, with every parameter typical and PC3 an I/O pin.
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
        FindingKind::SpeedGrade,
        FindingKind::Erratum,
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

/// The result of a conversion with `admux`, the reference
/// settled, with the pins at `pins`.
fn converted(board: Board, admux: u8, pins: &[(&str, f64)]) -> u16 {
    let mut mcu = idle(board);
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    // The oscillator that PB3 needs.
    set(&mut mcu, WDTCSR, WDIE);
    set(&mut mcu, ADMUX, admux);
    set(&mut mcu, ADCSRA, ADEN | BY_64);
    run_for(&mut mcu, 8_100).unwrap();
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [], "{admux:#010b}");
    result(&mut mcu)
}

/// The fault that a conversion stops the chip with.
fn refused(admux: u8) -> Fault {
    let mut mcu = idle(tiny());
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

/// Table 19-4: MUX3:0 0 to 11 are ADC0 to ADC11, on PA3 to PC2.
#[test]
fn each_channel_converts_its_own_pin() {
    for channel in 0..12 {
        let volts = |n: usize| if n == channel { 1.25 } else { 3.75 };
        let pins: Vec<_> = (0..12).map(|n| (PINS[n], volts(n))).collect();
        assert_eq!(converted(tiny(), channel as u8, &pins), 256, "ADC{channel}");
    }
}

/// Table 19-4: 0 V and the internal 1.1 V are channels of their own, and 1111
/// is reserved.
#[test]
fn ground_and_the_internal_reference_are_channels_and_1111_is_reserved() {
    assert_eq!(converted(tiny(), GROUND, &[]), 0);
    assert_eq!(converted(tiny(), INTERNAL, &[]), 225);
    assert_eq!(converted(tiny(), V1_1 | INTERNAL, &[]), 1023);
    let what = "an ADC conversion of a reserved channel (MUX3:0)";
    assert_eq!(refused(0b1111), undefined_in_adc(what));
}

/// Table 19-3: VCC, the voltage on PA0, or 1.1 V. 11 is reserved.
#[test]
fn refs_selects_the_reference() {
    let pins = [("PA4", 0.5505)];
    assert_eq!(converted(tiny(), 1, &pins), 112);
    assert_eq!(converted(tiny(), V1_1 | 1, &pins), 512);
    assert_eq!(converted(tiny(), EXTERNAL | 1, &[("PA4", 1.0), (AREF, 2.0)]), 512);
    let fault = format!("{:?}", refused(0b11 << 6 | 1));
    assert!(fault.contains("reserved"), "{fault}");
}

/// Table 19-4, note 1: "After switching to internal voltage reference the ADC
/// requires a settling time of 1ms before measurements are stable. [...] The
/// ADC must be enabled during the settling time."
#[test]
fn a_conversion_within_1_ms_of_selecting_the_internal_reference_is_a_finding() {
    for (admux, wait, findings) in [
        (V1_1 | GROUND, 7_900, vec![FindingKind::SetupTime]),
        (V1_1 | GROUND, 8_000, vec![]),
        (INTERNAL, 7_900, vec![FindingKind::SetupTime]),
        (INTERNAL, 8_000, vec![]),
        (GROUND, 0, vec![]),
    ] {
        let mut mcu = idle(tiny());
        set(&mut mcu, ADMUX, admux);
        set(&mut mcu, ADCSRA, ADEN | BY_64);
        run_for(&mut mcu, wait).unwrap();
        set(&mut mcu, ADCSRA, START);
        until_adif(&mut mcu);
        assert_eq!(kinds(&mcu), findings, "{admux:#010b} after {wait}");
    }
}

/// Table 19-2: 235 LSB at -40 °C, 300 at 25 °C, 360 at 85 °C and 375 at 105 °C.
/// Section 19.12: "the internal voltage reference must be selected".
#[test]
fn the_temperature_sensor_needs_the_1_1_v_reference() {
    for (celsius, code) in [(-40.0, 235), (25.0, 300), (85.0, 360), (105.0, 375)] {
        let board = tiny().temperature(celsius);
        assert_eq!(converted(board, V1_1 | SENSOR, &[]), code, "{celsius} °C");
    }
    let what = "the ADC's temperature sensor without the 1.1 V reference (REFS)";
    assert_eq!(refused(SENSOR), undefined_in_adc(what));
}

/// Table 19-1: the first conversion takes 25 cycles of the ADC's clock and the
/// next ones 13. Section 19.13.1: so does the next one after a change of REFS,
/// but not of MUX.
#[test]
fn the_first_conversion_and_one_after_a_change_of_refs_take_25_cycles() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUX, GROUND);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
    set(&mut mcu, ADMUX, INTERNAL);
    assert_eq!(takes(&mut mcu), 13);
    set(&mut mcu, ADMUX, V1_1 | INTERNAL);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
}

/// Sections 19.13.1, 19.13.4 and 19.13.5 to 19.13.7: the bits that the
/// registers have. ADLAR of ADCSRB left adjusts the result "immediately".
#[test]
fn the_registers_keep_the_bits_they_have() {
    let mut mcu = idle(tiny());
    for (register, kept) in
        [(ADMUX, 0b1100_1111), (ADCSRB, 0b1111), (DIDR0, 0xFF), (DIDR1, 0x0F), (DIDR2, 0x07)]
    {
        // The bits for the touch hardware are in the next test.
        set(&mut mcu, register, if register < DIDR0 { kept } else { 0xFF });
        assert_eq!(get(&mut mcu, register), kept);
        set(&mut mcu, register, 0);
    }
    hold(&mut mcu, "PA4", 3.76);
    set(&mut mcu, ADMUX, 1);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(result(&mut mcu), 770);
    set(&mut mcu, ADCSRB, 1 << 3);
    assert_eq!(result(&mut mcu), 770 << 6);
}

/// Sections 18.2.2, 19.13.1 and 19.13.4: REFEN, ADC0EN, VDEN, VDPD, ACLP, ACCE
/// and ACIRS1:0 are "reserved for QTouch, always write as zero". HSEL's
/// hysteresis is not modelled.
#[test]
fn the_bits_for_the_touch_hardware_and_the_hysteresis_fault() {
    let touch = "the hardware for capacitive touch sensing";
    for (register, bits, what) in [
        (ADMUX, vec![5, 4], touch),
        (ADCSRB, vec![7, 6], touch),
        (ACSRB, vec![5, 3, 1, 0], touch),
        (ACSRB, vec![7], "the analog comparator's hysteresis"),
    ] {
        for bit in bits {
            let mut mcu = idle(tiny());
            let fault = mcu.write(u32::from(register), Size::Byte, 1 << bit).unwrap_err();
            let fault = format!("{fault:?}");
            assert!(fault.contains(what), "{register:#x}, {bit}: {fault}");
        }
    }
    // HLEV does nothing without HSEL, and bit 4 is reserved.
    let mut mcu = idle(tiny());
    set(&mut mcu, ACSRB, 1 << 6 | 1 << 4 | ACME);
    assert_eq!(get(&mut mcu, ACSRB), 1 << 6 | ACME);
}

/// Sections 19.13.5 to 19.13.7: DIDR0 has AREF, AIN0, AIN1 and ADC0 to ADC4,
/// DIDR1 ADC5 to ADC8 and DIDR2 ADC9 to ADC11. "The corresponding PIN register
/// bit will always read as zero when this bit is set."
#[test]
fn each_didr_disables_the_digital_inputs_of_its_pins() {
    let mut mcu = idle(tiny());
    // PB3 is reliable while the watchdog runs.
    set(&mut mcu, WDTCSR, WDIE);
    for (pin, pue, didr, bits) in
        [(PINA, PUEA, DIDR0, 8), (PINB, PUEB, DIDR1, 4), (PINC, PUEC, DIDR2, 3)]
    {
        let all = (0xFF_u16 >> (8 - bits)) as u8;
        set(&mut mcu, pue, all);
        run_for(&mut mcu, 4).unwrap();
        for bit in 0..bits {
            set(&mut mcu, didr, 1 << bit);
            run_for(&mut mcu, 4).unwrap();
            assert_eq!(get(&mut mcu, pin) & all, all & !(1 << bit), "{didr:#x}, {bit}");
        }
    }
}

/// The result of the conversion that the source `adts` starts once `event` has
/// happened, and not before.
fn triggered(adts: u8, setup: &[(u16, u8)], event: impl FnOnce(&mut Standalone)) -> u16 {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PA5", 1.25);
    hold(&mut mcu, AIN0, 1.0);
    let ain1 = hold(&mut mcu, AIN1, 2.0);
    // INT0, PC2, and ICP1, PC1, start high.
    set(&mut mcu, PUEC, 1 << 2 | 1 << 1);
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

/// Table 19-6: the analog comparator, INT0, Timer/Counter0's compare match A
/// and overflow, and Timer/Counter1's compare match B, overflow and capture
/// start conversions.
#[test]
fn each_auto_trigger_source_starts_a_conversion() {
    let timer0 = |mcu: &mut Standalone| set(mcu, TCCR0B, 1);
    let timer1 = |mcu: &mut Standalone| set(mcu, TCCR1B, 1);
    // An output, which its port drives low.
    let low = |bit: u8| move |mcu: &mut Standalone| set(mcu, DDRC, 1 << bit);
    assert_eq!(triggered(0b001, &[], |_| ()), 256, "the analog comparator");
    assert_eq!(triggered(0b010, &[(MCUCR, 0b10)], low(2)), 256, "INT0");
    assert_eq!(triggered(0b011, &[], timer0), 256, "Timer/Counter0's compare match A");
    assert_eq!(triggered(0b100, &[], timer0), 256, "Timer/Counter0's overflow");
    assert_eq!(triggered(0b101, &[(OCR1BL, 0x10)], timer1), 256, "Timer/Counter1's match B");
    assert_eq!(triggered(0b110, &[], timer1), 256, "Timer/Counter1's overflow");
    // ICES1 clear selects the falling edge.
    assert_eq!(triggered(0b111, &[], low(1)), 256, "Timer/Counter1's capture");
}

// ---- the analog comparator ----

/// ACO with ACSRA, ACSRB, ADCSRA and ADMUX, and the pins as given, and the
/// kinds of the findings.
fn aco(registers: [u8; 4], pins: &[(&str, f64)]) -> (bool, Vec<FindingKind>) {
    let mut mcu = idle(tiny());
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    set(&mut mcu, WDTCSR, WDIE);
    for (addr, value) in [ACSRA, ACSRB, ADCSRA, ADMUX].into_iter().zip(registers) {
        set(&mut mcu, addr, value);
    }
    run_for(&mut mcu, 1_000).unwrap();
    (get(&mut mcu, ACSRA) & ACO != 0, kinds(&mcu))
}

/// Chapter 18: AIN0 is the positive input and AIN1 the negative one.
#[test]
fn the_comparator_compares_ain0_with_ain1() {
    for ([positive, negative], high) in [([3.0, 2.0], true), ([2.0, 3.0], false)] {
        assert_eq!(aco([0; 4], &[(AIN0, positive), (AIN1, negative)]), (high, vec![]));
    }
}

/// Section 18.2.1: ACBG selects the bandgap reference as the positive input.
#[test]
fn the_bandgap_is_a_positive_input() {
    for (volts, high) in [(1.0, true), (1.2, false)] {
        assert_eq!(aco([ACBG, 0, 0, 0], &[(AIN1, volts)]), (high, vec![]), "{volts} V");
    }
}

/// Table 18-1: the ADC's multiplexer selects the negative input with ACME set
/// and ADEN clear, and AIN1 is it otherwise.
#[test]
fn acme_selects_the_adcs_multiplexer_while_the_adc_is_off() {
    for channel in 0..12 {
        for (volts, high) in [(2.0, true), (3.0, false)] {
            // AIN1 and the other channels are on the other side of AIN0.
            let mut pins = vec![(AIN0, 2.5), (AIN1, 5.0 - volts)];
            pins.extend((0..12).map(|n| (PINS[n], if n == channel { volts } else { 5.0 - volts })));
            for (acsrb, adcsra, expected) in
                [(ACME, 0, high), (ACME, ADEN | BY_64, !high), (0, 0, !high)]
            {
                let result = aco([0, acsrb, adcsra, channel as u8], &pins);
                assert_eq!(result, (expected, vec![]), "ADC{channel}, {acsrb:#x}, {adcsra:#x}");
            }
        }
    }
}

/// Section 18.2.1: ACIC has the comparator capture Timer/Counter1.
#[test]
fn the_comparator_captures_timer_1_with_acic() {
    for (acic, captured) in [(0, false), (ACIC, true)] {
        let mut mcu = idle(tiny());
        hold(&mut mcu, AIN1, 2.0);
        let source = hold(&mut mcu, AIN0, 1.0);
        // ICES1, for the rising edge of ACO.
        set(&mut mcu, TCCR1B, 1 << 6 | 1);
        set(&mut mcu, ACSRA, acic);
        run_for(&mut mcu, 20).unwrap();
        set(&mut mcu, TIFR, 0xFF);
        mcu.sim.source_set(source, 3.0);
        run_for(&mut mcu, 20).unwrap();
        assert_eq!(get(&mut mcu, TIFR) & 1 << 3 != 0, captured, "ACIC {acic}");
    }
}
