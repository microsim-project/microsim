//! The ADC and the analog comparator of the ATtiny828 where they differ from
//! the other chips': chapters 14 and 15 of doc8371A, at 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;

use super::*;
use crate::asm::Asm;
use crate::attiny828::{PART, device};
use crate::testing::build_for;

// The registers' addresses in data memory, chapter 26.
const PINA: u16 = 0x20;
const PUEA: u16 = 0x23;
const DDRC: u16 = 0x29;
const PUEC: u16 = 0x2B;
const TIFR0: u16 = 0x35;
const TIFR1: u16 = 0x36;
const TCCR0B: u16 = 0x45;
const ACSRB: u16 = 0x4F;
const ACSRA: u16 = 0x50;
const WDTCSR: u16 = 0x60;
const EICRA: u16 = 0x69;
const ADCL: u16 = 0x78;
const ADCH: u16 = 0x79;
const ADCSRA: u16 = 0x7A;
const ADCSRB: u16 = 0x7B;
const ADMUXA: u16 = 0x7C;
const ADMUXB: u16 = 0x7D;
const DIDR0: u16 = 0x7E;
const DIDR1: u16 = 0x7F;
const TCCR1B: u16 = 0x81;
const OCR1BL: u16 = 0x8A;
const DIDR2: u16 = 0xDE;
const DIDR3: u16 = 0xDF;

/// REFS and MUX5 of ADMUXB (section 15.13.2).
const V1_1: u8 = 1 << 5;
const MUX5: u8 = 1 << 0;

/// MUX4:0 of the channels without a pin (table 51).
const GROUND: u8 = 0b1_1100;
const INTERNAL: u8 = 0b1_1101;
const SENSOR: u8 = 0b1_1110;
const SUPPLY: u8 = 0b1_1111;

/// Bits of ACSRA, and ACNMUX of 01 in ACSRB, which gives the comparator the
/// ADC's multiplexer (sections 14.1.1 and 14.1.2).
const ACPMUX2: u8 = 1 << 6;
const ACIC: u8 = 1 << 2;
const ACNMUX0: u8 = 1 << 2;

/// WDIE of WDTCSR, with which the watchdog runs.
const WDIE: u8 = 1 << 6;

/// ADPS for clocks of the ADC of 125 kHz.
const BY_64: u8 = 0b110;
/// The cycles of the chip's clock in one of the ADC's.
const ADC_CYCLE: u64 = 64;
/// ADCSRA for a conversion.
const START: u8 = ADEN | ADSC | BY_64;

/// The pins of AIN0 and AIN1 (table 21).
const AIN0: &str = "PA1";
const AIN1: &str = "PA2";

/// The pin of the channel `n`: table 51 has ADC0 to ADC27 in the order of the
/// ports.
fn pin(n: usize) -> String {
    format!("P{}{}", char::from(b"ABCD"[n / 8]), n % 8)
}

/// An ATtiny828 at 8 MHz, with every parameter typical and PD2 an I/O pin.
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

/// The result of a conversion with `admuxa` and `admuxb`, the reference
/// settled, with the pins at `pins`.
fn converted(board: Board, admuxa: u8, admuxb: u8, pins: &[(&str, f64)]) -> u16 {
    let mut mcu = idle(board);
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    // The oscillator that PD3 needs.
    set(&mut mcu, WDTCSR, WDIE);
    set(&mut mcu, ADMUXA, admuxa);
    set(&mut mcu, ADMUXB, admuxb);
    set(&mut mcu, ADCSRA, ADEN | BY_64);
    run_for(&mut mcu, 8_100).unwrap();
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [], "{admuxa:#010b}, {admuxb:#010b}");
    result(&mut mcu)
}

/// The fault that a conversion stops the chip with.
fn refused(admuxa: u8, admuxb: u8) -> Fault {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUXA, admuxa);
    set(&mut mcu, ADMUXB, admuxb);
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

/// Table 51: MUX5:0 0 to 27 are ADC0 to ADC27, on PA0 to PD3.
#[test]
fn each_channel_converts_its_own_pin() {
    let names: Vec<String> = (0..28).map(pin).collect();
    for channel in 0..28 {
        let volts = |n: usize| if n == channel { 1.25 } else { 3.75 };
        let pins: Vec<_> = (0..28).map(|n| (&names[n][..], volts(n))).collect();
        assert_eq!(converted(tiny(), channel as u8, 0, &pins), 256, "ADC{channel}");
    }
}

/// Section 30.1: "Port pin PD3 is not guaranteed to perform as a reliable input
/// when the Ultra Low Power (ULP) oscillator is not running."
#[test]
fn a_conversion_of_pd3_without_the_ulp_oscillator_is_a_finding() {
    for (channel, wdtcsr, findings) in
        [(27, 0, vec![FindingKind::Erratum]), (27, WDIE, vec![]), (26, 0, vec![])]
    {
        let mut mcu = idle(tiny());
        hold(&mut mcu, &pin(channel), 1.25);
        set(&mut mcu, WDTCSR, wdtcsr);
        set(&mut mcu, ADMUXA, channel as u8);
        run_for(&mut mcu, 4).unwrap();
        takes(&mut mcu);
        assert_eq!(kinds(&mcu), findings, "ADC{channel}, WDTCSR {wdtcsr:#x}");
    }
}

/// Table 51: 0 V, the internal 1.1 V and the supply voltage are channels of
/// their own.
#[test]
fn ground_the_internal_reference_and_the_supply_are_channels() {
    assert_eq!(converted(tiny(), GROUND, 0, &[]), 0);
    assert_eq!(converted(tiny(), INTERNAL, 0, &[]), 225);
    assert_eq!(converted(tiny(), INTERNAL, V1_1, &[]), 1023);
    assert_eq!(converted(tiny(), SUPPLY, 0, &[]), 1023);
}

/// Table 51: 100000 to 111111 are reserved.
#[test]
fn the_channels_with_mux5_are_reserved() {
    for mux in 0..32 {
        let what = "an ADC conversion of a reserved channel (MUX5:0)";
        assert_eq!(refused(mux, MUX5), undefined_in_adc(what), "{mux:#07b}");
    }
}

/// Table 52: VCC, or 1.1 V.
#[test]
fn refs_selects_the_reference() {
    let pins = [("PA1", 0.5505)];
    assert_eq!(converted(tiny(), 1, 0, &pins), 112);
    assert_eq!(converted(tiny(), 1, V1_1, &pins), 512);
}

/// Table 51, note 1: "After switching to internal voltage reference the ADC
/// requires a settling time of 1ms before measurements are stable. [...] The
/// ADC must be enabled during the settling time."
#[test]
fn a_conversion_within_1_ms_of_selecting_the_internal_reference_is_a_finding() {
    for (admuxa, refs, wait, findings) in [
        (GROUND, V1_1, 7_900, vec![FindingKind::SetupTime]),
        (GROUND, V1_1, 8_000, vec![]),
        (INTERNAL, 0, 7_900, vec![FindingKind::SetupTime]),
        (INTERNAL, 0, 8_000, vec![]),
        (GROUND, 0, 0, vec![]),
    ] {
        let mut mcu = idle(tiny());
        set(&mut mcu, ADMUXA, admuxa);
        set(&mut mcu, ADMUXB, refs);
        set(&mut mcu, ADCSRA, ADEN | BY_64);
        run_for(&mut mcu, wait).unwrap();
        set(&mut mcu, ADCSRA, START);
        until_adif(&mut mcu);
        assert_eq!(kinds(&mcu), findings, "{admuxa:#010b}, {refs:#010b} after {wait}");
    }
}

/// Table 50: 235 LSB at -40 °C, 300 at 25 °C and 360 at 85 °C. Section 15.12:
/// "The internal 1.1V reference must also be selected".
#[test]
fn the_temperature_sensor_needs_the_1_1_v_reference() {
    for (celsius, code) in [(-40.0, 235), (25.0, 300), (85.0, 360)] {
        let board = tiny().temperature(celsius);
        assert_eq!(converted(board, SENSOR, V1_1, &[]), code, "{celsius} °C");
    }
    let what = "the ADC's temperature sensor without the 1.1 V reference (REFS)";
    assert_eq!(refused(SENSOR, 0), undefined_in_adc(what));
}

/// Table 49: the first conversion takes 26 cycles of the ADC's clock and the
/// next ones 15, also after a change of the channel or of the reference.
#[test]
fn only_the_first_conversion_takes_26_cycles() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUXA, GROUND);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [26, 15]);
    set(&mut mcu, ADMUXA, SUPPLY);
    assert_eq!(takes(&mut mcu), 15);
    set(&mut mcu, ADMUXB, V1_1);
    assert_eq!(takes(&mut mcu), 15);
}

/// Table 49: the first conversion samples its input 15 cycles after it starts,
/// and the next ones 4.
#[test]
fn a_conversion_samples_after_15_cycles_and_then_4() {
    for (conversions, sampled) in [(0, 15), (1, 4)] {
        for (late, expected) in [(false, 819), (true, 204)] {
            let mut mcu = idle(tiny());
            let source = hold(&mut mcu, "PA1", 1.0);
            set(&mut mcu, ADMUXA, 1);
            for _ in 0..conversions {
                takes(&mut mcu);
            }
            let cycle = mcu.cycles();
            set(&mut mcu, ADCSRA, START | ADIF);
            let sample = adc(&mcu, |regs| regs.edge_from(cycle)) + sampled * ADC_CYCLE;
            let change = if late { sample + 1 } else { sample - 1 };
            while mcu.cycles() < change {
                mcu.step().unwrap();
            }
            mcu.sim.source_set(source, 4.0);
            until_adif(&mut mcu);
            assert_eq!(result(&mut mcu), expected, "after {conversions}, late {late}");
        }
    }
}

/// Table 49: an auto triggered conversion takes 15.5 cycles of the ADC's clock,
/// as the trigger resets the prescaler.
#[test]
fn an_auto_triggered_conversion_takes_15_5_cycles() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUXA, GROUND);
    takes(&mut mcu);
    set(&mut mcu, ADCSRB, 0b100);
    set(&mut mcu, TIFR0, 1);
    set(&mut mcu, ADCSRA, ADEN | ADATE | ADIF | BY_64);
    set(&mut mcu, TCCR0B, 1);
    while get(&mut mcu, TIFR0) & 1 == 0 {
        mcu.step().unwrap();
    }
    let overflow = mcu.cycles();
    let taken = until_adif(&mut mcu) - overflow;
    let expected = 15 * ADC_CYCLE + ADC_CYCLE / 2;
    assert!((expected..expected + 8).contains(&taken), "{taken}");
}

/// Sections 15.13.1, 15.13.2 and 15.13.5: the bits that the registers have.
/// ADLAR of ADCSRB left adjusts the result "immediately".
#[test]
fn the_registers_keep_the_bits_they_have() {
    let mut mcu = idle(tiny());
    for (register, kept) in [(ADMUXA, 0x1F), (ADMUXB, 0x21), (ADCSRB, 0x0F)] {
        set(&mut mcu, register, 0xFF);
        assert_eq!(get(&mut mcu, register), kept);
        set(&mut mcu, register, 0);
    }
    hold(&mut mcu, "PA1", 3.76);
    set(&mut mcu, ADMUXA, 1);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(result(&mut mcu), 770);
    set(&mut mcu, ADCSRB, 1 << 3);
    assert_eq!(result(&mut mcu), 770 << 6);
}

/// Sections 15.13.6 to 15.13.9: DIDR0 to DIDR3 have the pins' own bits of ports
/// A to D, "the corresponding bit in the PINxn register will always read zero".
#[test]
fn each_didr_disables_the_digital_inputs_of_its_port() {
    let mut mcu = idle(tiny());
    // PD3 is reliable while the watchdog runs.
    set(&mut mcu, WDTCSR, WDIE);
    for (port, didr, bits) in [(0, DIDR0, 8), (1, DIDR1, 8), (2, DIDR2, 8), (3, DIDR3, 4)] {
        let all = (0xFF_u16 >> (8 - bits)) as u8;
        set(&mut mcu, PUEA + 4 * port, all);
        run_for(&mut mcu, 4).unwrap();
        for bit in 0..bits {
            set(&mut mcu, didr, 1 << bit);
            run_for(&mut mcu, 4).unwrap();
            assert_eq!(get(&mut mcu, PINA + 4 * port), all & !(1 << bit), "{didr:#x}, {bit}");
            assert_eq!(get(&mut mcu, didr), 1 << bit);
        }
    }
    set(&mut mcu, DIDR3, 0xF0);
    assert_eq!(get(&mut mcu, DIDR3), 0, "bits 7 to 4 read as zero");
}

/// The result of the conversion that the source `adts` starts once `event` has
/// happened, and not before.
fn triggered(adts: u8, setup: &[(u16, u8)], event: impl FnOnce(&mut Standalone)) -> u16 {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PA5", 1.25);
    hold(&mut mcu, AIN0, 1.0);
    let ain1 = hold(&mut mcu, AIN1, 2.0);
    // INT0, PC1, and ICP1, PC5, start high.
    set(&mut mcu, PUEC, 1 << 1 | 1 << 5);
    run_for(&mut mcu, 8).unwrap();
    for &(register, value) in setup {
        set(&mut mcu, register, value);
    }
    set(&mut mcu, ADMUXA, 5);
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

/// Table 54: the analog comparator, INT0, Timer/Counter0's compare match A and
/// overflow, and Timer/Counter1's compare match B, overflow and capture start
/// conversions.
#[test]
fn each_auto_trigger_source_starts_a_conversion() {
    let timer0 = |mcu: &mut Standalone| set(mcu, TCCR0B, 1);
    let timer1 = |mcu: &mut Standalone| set(mcu, TCCR1B, 1);
    // An output, which its port drives low.
    let low = |bit: u8| move |mcu: &mut Standalone| set(mcu, DDRC, 1 << bit);
    assert_eq!(triggered(0b001, &[], |_| ()), 256, "the analog comparator");
    assert_eq!(triggered(0b010, &[(EICRA, 0b10)], low(1)), 256, "INT0");
    assert_eq!(triggered(0b011, &[], timer0), 256, "Timer/Counter0's compare match A");
    assert_eq!(triggered(0b100, &[], timer0), 256, "Timer/Counter0's overflow");
    assert_eq!(triggered(0b101, &[(OCR1BL, 0x10)], timer1), 256, "Timer/Counter1's match B");
    assert_eq!(triggered(0b110, &[], timer1), 256, "Timer/Counter1's overflow");
    // ICES1 clear selects the falling edge.
    assert_eq!(triggered(0b111, &[], low(5)), 256, "Timer/Counter1's capture");
}

// ---- the analog comparator ----

/// ACO with ACSRA, ACSRB, ADCSRA and ADMUXA, and the pins as given, and the
/// kinds of the findings.
fn aco(registers: [u8; 4], pins: &[(&str, f64)]) -> (bool, Vec<FindingKind>) {
    let mut mcu = idle(tiny());
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    set(&mut mcu, WDTCSR, WDIE);
    for (addr, value) in [ACSRA, ACSRB, ADCSRA, ADMUXA].into_iter().zip(registers) {
        set(&mut mcu, addr, value);
    }
    run_for(&mut mcu, 1_000).unwrap();
    (get(&mut mcu, ACSRA) & ACO != 0, kinds(&mcu))
}

/// Tables 47 and 48: AIN0 is the positive input and AIN1 the negative one.
#[test]
fn the_comparator_compares_ain0_with_ain1() {
    for ([positive, negative], high) in [([3.0, 2.0], true), ([2.0, 3.0], false)] {
        assert_eq!(aco([0; 4], &[(AIN0, positive), (AIN1, negative)]), (high, vec![]));
    }
}

/// Table 48: ACPMUX2 selects the bandgap reference as the positive input.
#[test]
fn the_bandgap_is_a_positive_input() {
    for (volts, high) in [(1.0, true), (1.2, false)] {
        assert_eq!(aco([ACPMUX2, 0, 0, 0], &[(AIN1, volts)]), (high, vec![]), "{volts} V");
    }
}

/// Table 47: ACNMUX of 01 selects the output of the ADC's multiplexer as the
/// negative input. Chapter 14 does not ask for the ADC to be off.
#[test]
fn the_adcs_multiplexer_selects_the_negative_input() {
    let names: Vec<String> = (0..28).map(pin).collect();
    for channel in (0..28).filter(|n| *n != 1) {
        for (volts, high) in [(2.0, true), (3.0, false)] {
            // The others are on the other side.
            let pins: Vec<_> = (0..28)
                .map(|n| match n {
                    1 => (AIN0, 2.5),
                    _ if n == channel => (&names[n][..], volts),
                    _ => (&names[n][..], 5.0 - volts),
                })
                .collect();
            for adcsra in [0, ADEN | BY_64] {
                let result = aco([0, ACNMUX0, adcsra, channel as u8], &pins);
                assert_eq!(result, (high, vec![]), "ADC{channel}, ADCSRA {adcsra:#x}");
            }
        }
    }
}

/// Section 14.1.1: ACIC has the comparator capture Timer/Counter1.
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
        set(&mut mcu, TIFR1, 0xFF);
        mcu.sim.source_set(source, 3.0);
        run_for(&mut mcu, 20).unwrap();
        assert_eq!(get(&mut mcu, TIFR1) & 1 << 5 != 0, captured, "ACIC {acic}");
    }
}

/// Section 14.1.2: the bits that ACSRB has. The hysteresis is not modelled, and
/// tables 47 and 48 have reserved inputs.
#[test]
fn acsrb_faults_with_what_is_not_modelled() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ACSRB, 0b0111_0100);
    assert_eq!(get(&mut mcu, ACSRB), 0b0100_0100);
    set(&mut mcu, ACSRB, 0);
    let mut refused = |value: u8, what: &str| {
        let fault = mcu.write(u32::from(ACSRB), Size::Byte, value.into()).unwrap_err();
        let fault = format!("{fault:?}");
        assert!(fault.contains(what), "{fault}");
    };
    refused(1 << 7, "the analog comparator's hysteresis");
    for reserved in [0b0001, 0b0010, 0b0011, 0b1000, 0b1100] {
        refused(reserved, "a reserved input of the analog comparator");
    }
}

/// Section 15.13.1: a change of MUX5:0 during a conversion "will not go into
/// effect until the conversion is complete". What the comparator on the
/// multiplexer gets until then is not said.
#[test]
fn a_change_of_the_channel_during_a_conversion_faults_with_the_comparator_on_it() {
    for (register, value) in [(ADMUXA, 5), (ADMUXB, MUX5)] {
        for (acnmux, faults) in [(0, false), (ACNMUX0, true)] {
            let mut mcu = idle(tiny());
            for n in 0..8 {
                hold(&mut mcu, &pin(n), 1.0);
            }
            set(&mut mcu, ACSRB, acnmux);
            set(&mut mcu, ADCSRA, START);
            run_for(&mut mcu, 200).unwrap();
            let written = mcu.write(u32::from(register), Size::Byte, u32::from(value));
            assert_eq!(written.is_err(), faults, "{register:#x}: {written:?}");
            if !faults {
                until_adif(&mut mcu);
                assert_eq!(get(&mut mcu, register), value);
            }
        }
    }
}
