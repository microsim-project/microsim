//! The ADC and the analog comparator of the ATtiny85 where they differ from
//! the ATtiny84A's: chapters 16 and 17 of doc2586Q, at 8 MHz.

use microsim_core::param::Param;
use microsim_core::peripheral::Size;

use super::*;
use crate::asm::Asm;
use crate::attiny85::{PART, device};
use crate::testing::build_for;

// The registers' addresses in data memory, chapter 23.
const ADCSRB: u16 = 0x23;
const ADCL: u16 = 0x24;
const ADCH: u16 = 0x25;
const ADCSRA: u16 = 0x26;
const ADMUX: u16 = 0x27;
const ACSR: u16 = 0x28;
const DIDR0: u16 = 0x34;
const PCMSK: u16 = 0x35;
const PINB: u16 = 0x36;
const DDRB: u16 = 0x37;
const PORTB: u16 = 0x38;
const OCR0B: u16 = 0x48;
const TCCR0B: u16 = 0x53;
const MCUCR: u16 = 0x55;
const GIFR: u16 = 0x5A;
const GIMSK: u16 = 0x5B;

/// ADMUX's REFS2:0, bits 4, 7 and 6 (table 17-3).
const VCC_REF: u8 = 0;
const AREF: u8 = 1 << 6;
const INT_1V1: u8 = 1 << 7;
const RESERVED: u8 = 1 << 7 | 1 << 6;
const INT_2V56: u8 = 1 << 7 | 1 << 4;
const INT_2V56_BYPASSED: u8 = 1 << 7 | 1 << 6 | 1 << 4;

/// MUX3:0 for the bandgap reference, GND, the reserved channel and the
/// temperature sensor (table 17-4).
const VBG: u8 = 0b1100;
const GND: u8 = 0b1101;
const NONE: u8 = 0b1110;
const SENSOR: u8 = 0b1111;

const BIN: u8 = 1 << 7;
const IPR: u8 = 1 << 5;

/// ADPS for clocks of the ADC of 125 kHz.
const BY_64: u8 = 0b110;
/// The cycles of the chip's clock in one of the ADC's.
const ADC_CYCLE: u64 = 64;
/// ADCSRA for a conversion.
const START: u8 = ADEN | ADSC | BY_64;

/// The pins of ADC0 to ADC3 (table 17-4).
const PINS: [&str; 4] = ["PB5", "PB2", "PB4", "PB3"];

/// An ATtiny85 at 8 MHz, with every parameter typical and PB5 an I/O pin.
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

/// The fault that a conversion stops the chip with, whose supply is `vcc`.
fn refused_at(vcc: f64, admux: u8, adcsrb: u8, pins: &[(&str, f64)]) -> Fault {
    let mut mcu = idle(tiny());
    mcu.volts_set(vcc);
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    set(&mut mcu, ADCSRB, adcsrb);
    set(&mut mcu, ADMUX, admux);
    set(&mut mcu, ADCSRA, START);
    run_for(&mut mcu, 3_000).unwrap_err()
}

fn refused(admux: u8, adcsrb: u8, pins: &[(&str, f64)]) -> Fault {
    refused_at(VCC, admux, adcsrb, pins)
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

/// Table 17-4: MUX3:0 0 to 3 are ADC0 to ADC3, on PB5, PB2, PB4 and PB3.
#[test]
fn each_channel_converts_its_own_pin() {
    for channel in 0..4 {
        let volts = |n: usize| if n == channel { 1.25 } else { 3.75 };
        let pins: Vec<_> = (0..4).map(|n| (PINS[n], volts(n))).collect();
        assert_eq!(converted(tiny(), channel as u8, 0, &pins), 256, "ADC{channel}");
    }
}

/// Table 17-4: VBG, 1.1 V, and GND are channels of their own.
#[test]
fn the_bandgap_and_gnd_are_channels() {
    assert_eq!(converted(tiny(), VBG, 0, &[]), 225);
    assert_eq!(converted(tiny(), INT_2V56 | VBG, 0, &[]), 440);
    assert_eq!(converted(tiny(), GND, 0, &[]), 0);
}

/// Table 17-4: 1110 selects nothing.
#[test]
fn the_reserved_channel_faults() {
    let what = "an ADC conversion of a reserved channel (MUX3:0)";
    assert_eq!(refused(NONE, 0, &[]), undefined_in_adc(what));
}

/// Table 17-3: VCC, AREF on PB0, 1.1 V, 2.56 V, and 2.56 V with a capacitor on
/// PB0. REFS2 does not matter to the first two.
#[test]
fn refs_selects_the_reference() {
    let pins = [("PB2", 0.5505)];
    let with_aref = [("PB2", 0.5505), ("PB0", 2.5)];
    for refs2 in [0, 1 << 4] {
        assert_eq!(converted(tiny(), VCC_REF | refs2 | 1, 0, &pins), 112);
        assert_eq!(converted(tiny(), AREF | refs2 | 1, 0, &with_aref), 225);
    }
    for (refs, code) in [(INT_1V1, 512), (INT_2V56, 220), (INT_2V56_BYPASSED, 220)] {
        assert_eq!(converted(tiny(), refs | 1, 0, &pins), code, "{refs:#010b}");
    }
    let fault = undefined_in_adc("a reserved reference of the ADC (REFS)");
    assert_eq!(refused(RESERVED | 1, 0, &pins), fault);
}

/// Table 17-3, note 1: "The device requires a supply voltage of 3V in order to
/// generate 2.56V reference voltage."
#[test]
fn the_2_56_v_reference_needs_3_v() {
    let fault = undefined_in_adc("the ADC's 2.56 V reference with VCC below 3 V (REFS)");
    assert_eq!(refused_at(2.9, INT_2V56 | GND, 0, &[]), fault);
}

/// Table 17-3: REFS 111 has the reference on PB0, where only its bypass
/// capacitor may be.
#[test]
fn the_bypassed_reference_faults_on_a_pin_that_is_held() {
    let what =
        "an internal reference of the ADC on a pin that something else holds at a voltage (REFS)";
    let fault = refused(INT_2V56_BYPASSED | GND, 0, &[("PB0", 1.0)]);
    assert_eq!(fault, undefined_in_adc(what));
}

/// Section 10.3.1: "Pullup and output driver are disabled on PB0 when the pin
/// is used as an external reference or Internal Voltage Reference with external
/// capacitor at the AREF pin."
#[test]
fn aref_takes_pb0_from_its_port() {
    for ddr in [1, 0] {
        let mut mcu = idle(tiny());
        set(&mut mcu, PORTB, 1);
        set(&mut mcu, DDRB, ddr);
        let pb0 = mcu.pad("PB0").unwrap();
        for (refs, level) in [
            (VCC_REF, Level::High),
            (AREF, Level::Floating),
            (INT_1V1, Level::High),
            (INT_2V56, Level::High),
            (INT_2V56_BYPASSED, Level::Floating),
        ] {
            set(&mut mcu, ADMUX, refs);
            run_for(&mut mcu, 4).unwrap();
            assert_eq!(mcu.nets().level(pb0), level, "{refs:#010b}");
        }
    }
}

/// Section 17.13.1: whenever REFS2:0 "are changed, the next conversion will
/// take 25 ADC clock cycles".
#[test]
fn the_conversion_after_a_change_of_refs_takes_25_cycles() {
    let mut mcu = idle(tiny());
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
    set(&mut mcu, ADMUX, INT_1V1 | GND);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
    set(&mut mcu, ADMUX, INT_2V56 | GND);
    assert_eq!([takes(&mut mcu), takes(&mut mcu)], [25, 13]);
    set(&mut mcu, ADMUX, INT_2V56 | VBG);
    assert_eq!(takes(&mut mcu), 13, "MUX3:0 alone");
}

/// Table 17-4, note 2: "After switching to internal voltage reference the ADC
/// requires a settling time of 1ms before measurements are stable. [...] The
/// ADC must be enabled during the settling time."
#[test]
fn a_conversion_within_1_ms_of_selecting_an_internal_reference_is_a_finding() {
    for (admux, wait, findings) in [
        (INT_1V1 | GND, 7_900, vec![FindingKind::SetupTime]),
        (INT_1V1 | GND, 8_000, vec![]),
        (VBG, 7_900, vec![FindingKind::SetupTime]),
        (VBG, 8_000, vec![]),
        (GND, 0, vec![]),
    ] {
        let mut mcu = idle(tiny());
        set(&mut mcu, ADMUX, admux);
        set(&mut mcu, ADCSRA, ADEN | BY_64);
        run_for(&mut mcu, wait).unwrap();
        set(&mut mcu, ADCSRA, START);
        until_adif(&mut mcu);
        assert_eq!(kinds(&mcu), findings, "{admux:#010b} after {wait}");
    }
    // From one to the other.
    let mut mcu = idle(tiny());
    set(&mut mcu, ADMUX, INT_1V1 | GND);
    set(&mut mcu, ADCSRA, ADEN | BY_64);
    run_for(&mut mcu, 8_000).unwrap();
    set(&mut mcu, ADMUX, INT_2V56 | GND);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [FindingKind::SetupTime]);
}

/// Table 17-4: the inputs of the differential channels, by MUX3:1. MUX0 selects
/// a gain of 1 or 20. Section 17.11.3: with BIN the result is (VPOS - VNEG) ·
/// GAIN · 512 / VREF, in two's complement. Section 17.13.4: IPR reverses the
/// polarity.
#[test]
fn each_differential_channel_has_its_inputs_gain_and_polarity() {
    let volts = [2.0, 2.03, 2.07, 2.15];
    let pins: Vec<_> = PINS.into_iter().zip(volts).collect();
    for (mux, positive, negative) in
        [(0b0100, 2, 2), (0b0110, 2, 3), (0b1000, 0, 0), (0b1010, 0, 1)]
    {
        for (gain, bit) in [(1.0, 0), (20.0, 1)] {
            for (ipr, sign) in [(0, 1.0), (IPR, -1.0)] {
                let difference: f64 = (volts[positive] - volts[negative]) * sign * gain;
                let code = (difference * 512.0 / VCC).floor() as i16 as u16 & 0x3FF;
                assert_eq!(converted(tiny(), mux | bit, BIN | ipr, &pins), code, "{mux:#06b}");
            }
        }
    }
}

/// Section 17.11.2: without BIN the result is (VPOS - VNEG) · GAIN · 1024 /
/// VREF. Section 17.13.4: IPR allows it for a VPOS below VNEG.
#[test]
fn ipr_reverses_a_unipolar_conversion() {
    let pins = [("PB5", 2.0), ("PB2", 3.25)];
    assert_eq!(converted(tiny(), 0b1010, IPR, &pins), 256);
}

/// A negative difference in the unipolar mode is "saturated to zero" by section
/// 17.11.2, and "saturated to the voltage reference" by section 17.13.4.
#[test]
fn a_negative_difference_without_bin_faults() {
    let what = "a differential ADC conversion of a negative voltage in unipolar mode (ADCSRB BIN)";
    let fault = refused(0b1010, 0, &[("PB5", 1.0), ("PB2", 2.0)]);
    assert_eq!(fault, undefined_in_adc(what));
}

/// Table 17-2: 230 LSB at -40 °C, 300 at 25 °C and 370 at 85 °C. Section 17.12:
/// "The internal 1.1V reference must also be selected".
#[test]
fn the_temperature_sensor_needs_the_1_1_v_reference() {
    for (celsius, code) in [(-40.0, 230), (25.0, 300), (85.0, 370)] {
        let board = tiny().temperature(celsius);
        assert_eq!(converted(board, INT_1V1 | SENSOR, 0, &[]), code, "{celsius} °C");
    }
    let what = "the ADC's temperature sensor without the 1.1 V reference (REFS)";
    for refs in [VCC_REF, INT_2V56] {
        assert_eq!(refused(refs | SENSOR, 0, &[]), undefined_in_adc(what));
    }
}

/// Section 17.13.1: ADLAR is bit 5 of ADMUX, and all its bits are R/W. Section
/// 17.13.4: bits 4 and 3 of ADCSRB "will always read as zero".
#[test]
fn admux_has_adlar_and_adcsrb_two_reserved_bits() {
    let mut mcu = idle(tiny());
    for (register, kept) in [(ADMUX, 0xFF), (ADCSRB, 0b1110_0111)] {
        set(&mut mcu, register, 0xFF);
        assert_eq!(get(&mut mcu, register), kept);
        set(&mut mcu, register, 0);
    }
    hold(&mut mcu, "PB2", 3.76);
    set(&mut mcu, ADMUX, 1);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(result(&mut mcu), 770);
    set(&mut mcu, ADMUX, 1 << 5 | 1);
    assert_eq!(result(&mut mcu), 770 << 6);
}

/// Section 17.13.5: AIN0D and AIN1D of DIDR0 are for PB0 and PB1, ADC1D for
/// PB2, ADC3D for PB3, ADC2D for PB4 and ADC0D for PB5: the pins' own bits.
#[test]
fn didr0_disables_the_digital_inputs_of_port_b() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PORTB, 0xFF);
    run_for(&mut mcu, 4).unwrap();
    for bit in 0..6 {
        set(&mut mcu, DIDR0, 1 << bit);
        run_for(&mut mcu, 4).unwrap();
        assert_eq!(get(&mut mcu, PINB), 0x3F & !(1 << bit));
        assert_eq!(get(&mut mcu, DIDR0), 1 << bit);
    }
    set(&mut mcu, DIDR0, 0xC0);
    assert_eq!(get(&mut mcu, DIDR0), 0, "bits 7 and 6 read as zero");
}

/// Section 17.13.5 has a disabled input "always read as zero", and tables 10-4
/// and 10-5 have ADCnD be DIEOV, which enables it if the pin change interrupt
/// does DIEOE.
#[test]
fn a_pin_change_interrupt_on_a_disabled_input_faults() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PORTB, 1 << 3);
    set(&mut mcu, DIDR0, 1 << 3);
    set(&mut mcu, PCMSK, 1 << 3);
    let fault = mcu.write(u32::from(GIMSK), Size::Byte, 1 << 5).unwrap_err();
    let what = "a pin change or start condition interrupt on a pin whose digital input is \
                disabled (DIDRn)";
    let fault = format!("{fault:?}");
    assert!(fault.contains(what), "{fault}");
}

/// Table 10-5 has AIN0D be the DIEOV of PB0 likewise, where USISIE does DIEOE.
#[test]
fn the_usis_start_condition_interrupt_on_a_disabled_input_faults() {
    let mut mcu = idle(tiny());
    set(&mut mcu, PORTB, 0b101);
    set(&mut mcu, DIDR0, 1);
    // USICR: USISIE and the two-wire mode, clocked by SCL.
    let fault = mcu.write(0x2D, Size::Byte, 0b1010_1000).unwrap_err();
    let fault = format!("{fault:?}");
    assert!(fault.contains("on a pin whose digital input is disabled (DIDRn)"), "{fault}");
}

/// The result of the conversion that the source `adts` starts once `event` has
/// happened, and not before.
fn triggered(adts: u8, setup: &[(u16, u8)], event: impl FnOnce(&mut Standalone)) -> u16 {
    let mut mcu = idle(tiny());
    hold(&mut mcu, "PB3", 1.25);
    set(&mut mcu, PORTB, 1 << 2);
    run_for(&mut mcu, 8).unwrap();
    for &(register, value) in setup {
        set(&mut mcu, register, value);
    }
    set(&mut mcu, GIFR, 0xFF);
    set(&mut mcu, ADMUX, 3);
    set(&mut mcu, ADCSRB, adts);
    set(&mut mcu, ADCSRA, ADEN | ADATE | BY_64);
    run_for(&mut mcu, 4_000).unwrap();
    assert!(!adc(&mcu, |regs| regs.adif), "{adts:#05b}");
    event(&mut mcu);
    until_adif(&mut mcu);
    result(&mut mcu)
}

/// Table 17-6: INT0, Timer/Counter0's compare match A, overflow and compare
/// match B, and the pin change interrupt request start conversions. Section
/// 17.4: they do so with their interrupts disabled.
#[test]
fn each_auto_trigger_source_starts_a_conversion() {
    let timer = |mcu: &mut Standalone| set(mcu, TCCR0B, 1);
    let pb2 = |mcu: &mut Standalone| set(mcu, PORTB, 0);
    // PB2 as an output, which its port drives low.
    let low = |mcu: &mut Standalone| {
        pb2(mcu);
        set(mcu, DDRB, 1 << 2);
    };
    assert_eq!(triggered(0b010, &[(MCUCR, 0b10)], low), 256, "INT0");
    assert_eq!(triggered(0b011, &[], timer), 256, "compare match A");
    assert_eq!(triggered(0b100, &[], timer), 256, "overflow");
    assert_eq!(triggered(0b101, &[(OCR0B, 0x10)], timer), 256, "compare match B");
    assert_eq!(triggered(0b110, &[(PCMSK, 1 << 2)], low), 256, "a pin change");
}

/// Table 17-6 has no source 111.
#[test]
fn the_reserved_auto_trigger_source_faults() {
    let mut mcu = idle(tiny());
    set(&mut mcu, ADCSRB, 0b111);
    let written = mcu.write(u32::from(ADCSRA), Size::Byte, u32::from(ADEN | ADATE));
    let fault = format!("{:?}", written.unwrap_err());
    assert!(fault.contains("a reserved auto trigger source of the ADC (ADTS)"), "{fault}");
}

// ---- the analog comparator ----

/// ACO as ACSR reads it, with ADCSRA, ADMUX and ADCSRB, and the pins as given.
fn aco([adcsra, admux, adcsrb]: [u8; 3], pins: &[(&str, f64)]) -> bool {
    let mut mcu = idle(tiny());
    for &(pin, volts) in pins {
        hold(&mut mcu, pin, volts);
    }
    for (addr, value) in [(ADCSRA, adcsra), (ADMUX, admux), (ADCSRB, adcsrb)] {
        set(&mut mcu, addr, value);
    }
    run_for(&mut mcu, 1_000).unwrap();
    assert_eq!(kinds(&mcu), []);
    get(&mut mcu, ACSR) & ACO != 0
}

/// Table 16-1: AIN1, PB1, is the negative input, or with ACME set and ADEN
/// clear one of ADC0 to ADC3, by MUX1:0 alone. AIN0 is PB0.
#[test]
fn the_comparator_takes_ain1_or_a_channel_of_the_adc() {
    for (volts, high) in [(2.0, true), (3.0, false)] {
        assert_eq!(aco([0; 3], &[("PB0", 2.5), ("PB1", volts)]), high);
        for (channel, pin) in (0..).zip(PINS) {
            let pins = [("PB0", 2.5), (pin, volts), ("PB1", 5.0 - volts)];
            for others in [0, 0b1100] {
                assert_eq!(aco([0, channel | others, ACME], &pins), high, "ADC{channel}");
            }
            let enabled = [ADEN | BY_64, channel, ACME];
            assert_eq!(aco(enabled, &pins), !high, "ADC{channel}, ADEN");
        }
    }
}

/// A trigger that a pin drives, with a sleep mode that stops the ADC's clock,
/// has no defined conversion.
#[test]
fn power_down_with_a_pin_change_as_the_trigger_faults() {
    let mut mcu = build_for(tiny(), |a| {
        a.ldi(16, 0b110).sts(ADCSRB, 16).ldi(16, ADEN | ADATE | BY_64).sts(ADCSRA, 16);
        a.ldi(16, 1 << 5 | 0b10 << 3).sts(MCUCR, 16).sleep().halt();
    });
    let what = "a sleep mode that stops the ADC's clock with a pin change interrupt triggering it \
                (ADTS)";
    assert_eq!(mcu.run(100), Err(undefined_in_adc(what)));
}

/// Reading a floating pin is a finding, as on the other chips.
#[test]
fn a_floating_channel_is_a_finding() {
    let mut mcu = idle(tiny());
    let pb3 = mcu.pad("PB3").unwrap();
    assert_eq!(mcu.nets().level(pb3), Level::Floating);
    set(&mut mcu, ADMUX, 3);
    set(&mut mcu, ADCSRA, START);
    until_adif(&mut mcu);
    assert_eq!(kinds(&mcu), [FindingKind::FloatingInput]);
}
